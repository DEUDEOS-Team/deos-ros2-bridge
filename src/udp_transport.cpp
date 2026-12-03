#include "deos_ros_bridge/udp_transport.hpp"
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <poll.h>
#include <iostream>

UdpTransport::UdpTransport() : socket_fd_(-1) {
    std::memset(&remote_addr_, 0, sizeof(remote_addr_));
}

UdpTransport::UdpTransport(const std::string& remote_ip, uint16_t remote_port)
    : socket_fd_(-1)
{
    init(remote_ip, remote_port);
}

UdpTransport::~UdpTransport() {
    close();
}

UdpTransport::UdpTransport(UdpTransport&& other) noexcept
    : remote_ip_(std::move(other.remote_ip_)),
      remote_port_(other.remote_port_),
      socket_fd_(other.socket_fd_.exchange(-1)),
      remote_addr_(other.remote_addr_),
      rx_callback_(std::move(other.rx_callback_))
{
    std::memset(&other.remote_addr_, 0, sizeof(other.remote_addr_));
}

UdpTransport& UdpTransport::operator=(UdpTransport&& other) noexcept {
    if (this != &other) {
        close();
        remote_ip_ = std::move(other.remote_ip_);
        remote_port_ = other.remote_port_;
        socket_fd_.store(other.socket_fd_.exchange(-1));
        remote_addr_ = other.remote_addr_;
        rx_callback_ = std::move(other.rx_callback_);
        std::memset(&other.remote_addr_, 0, sizeof(other.remote_addr_));
    }
    return *this;
}

bool UdpTransport::init(const std::string& remote_ip, uint16_t remote_port,
                        const std::string& interface)
{
    close();

    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        std::cerr << "[UdpTransport] Failed to create socket: " << std::strerror(errno) << std::endl;
        return false;
    }

    int reuse = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    // Pre-size kernel socket buffers to prevent micro-burst drops under high-rate telemetry
    int sock_buf_bytes = 262144;
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &sock_buf_bytes, sizeof(sock_buf_bytes));
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sock_buf_bytes, sizeof(sock_buf_bytes));

    std::memset(&remote_addr_, 0, sizeof(remote_addr_));
    remote_addr_.sin_family = AF_INET;
    remote_addr_.sin_port = htons(remote_port);
    if (inet_pton(AF_INET, remote_ip.c_str(), &remote_addr_.sin_addr) <= 0) {
        std::cerr << "[UdpTransport] Invalid remote IP: " << remote_ip << std::endl;
        ::close(fd);
        return false;
    }

    sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    local_addr.sin_port = htons(remote_port);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&local_addr), sizeof(local_addr)) < 0) {
        std::cerr << "[UdpTransport] Failed to bind local UDP port " << remote_port
                  << ": " << std::strerror(errno) << std::endl;
        ::close(fd);
        return false;
    }

    // Keep the socket unconnected so the source address is selected after link-up.
    // Binding to a device prevents routing STM32 traffic through Wi-Fi.
    if (!interface.empty() &&
        setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, interface.c_str(),
                   interface.size() + 1) < 0) {
        std::cerr << "[UdpTransport] Failed to bind interface " << interface
                  << ": " << std::strerror(errno) << std::endl;
        ::close(fd);
        return false;
    }

    remote_ip_ = remote_ip;
    remote_port_ = remote_port;
    socket_fd_.store(fd, std::memory_order_release);
    std::cout << "[UdpTransport] Local UDP port " << remote_port << ", remote target: "
              << remote_ip << ":" << remote_port << ", interface: "
              << (interface.empty() ? "automatic" : interface) << std::endl;
    return true;
}

bool UdpTransport::send_iovec(const struct iovec* iov, size_t iovcnt) {
    const int fd = socket_fd_.load(std::memory_order_acquire);
    if (fd < 0 || iov == nullptr || iovcnt == 0) {
        return false;
    }

    struct msghdr msg{};
    msg.msg_name = &remote_addr_;
    msg.msg_namelen = sizeof(remote_addr_);
    msg.msg_iov = const_cast<struct iovec*>(iov);
    msg.msg_iovlen = iovcnt;

    size_t total_expected = 0;
    for (size_t i = 0; i < iovcnt; ++i) {
        total_expected += iov[i].iov_len;
    }

    std::lock_guard<std::mutex> lock(send_mutex_);
    const ssize_t sent = sendmsg(fd, &msg, MSG_NOSIGNAL);
    return sent == static_cast<ssize_t>(total_expected);
}

bool UdpTransport::send(const void* data, size_t length) {
    if (data == nullptr || length == 0) {
        return false;
    }
    struct iovec iov{};
    iov.iov_base = const_cast<void*>(data);
    iov.iov_len = length;
    return send_iovec(&iov, 1);
}

void UdpTransport::close() {
    const int fd = socket_fd_.exchange(-1, std::memory_order_acq_rel);
    if (fd >= 0) {
        ::close(fd);
    }
}

void UdpTransport::poll(int timeout_ms) {
    const int fd = socket_fd_.load(std::memory_order_acquire);
    if (fd < 0) return;

    struct pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;

    const int ret = ::poll(&pfd, 1, timeout_ms);
    if (ret <= 0 || !(pfd.revents & POLLIN)) {
        return;
    }

    // Drain all queued UDP datagrams per poll wakeup to minimize syscall overhead and jitter
    alignas(8) uint8_t buffer[256];
    for (int burst = 0; burst < 64; ++burst) {
        sockaddr_in sender{};
        socklen_t sender_len = sizeof(sender);
        const ssize_t received = recvfrom(fd, buffer, sizeof(buffer), MSG_DONTWAIT,
                                          reinterpret_cast<sockaddr*>(&sender), &sender_len);
        if (received < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (received > 0 && rx_callback_ &&
            sender.sin_addr.s_addr == remote_addr_.sin_addr.s_addr &&
            sender.sin_port == remote_addr_.sin_port) {
            rx_callback_(buffer, static_cast<size_t>(received));
        }
    }
}
