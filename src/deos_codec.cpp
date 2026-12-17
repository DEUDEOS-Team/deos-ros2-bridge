#include "deos_ros_bridge/deos_codec.hpp"

#include <cstring>
#include "universal_frame.hpp"

namespace deos {

DeosCodec::DeosCodec(uint8_t source_node_id)
    : source_node_id_(source_node_id), tx_seq_(0)
{
}

bool DeosCodec::send_frame(ITransport& transport,
                           uint8_t priority, uint8_t msg_class, uint8_t service,
                           uint8_t destination, uint8_t command,
                           const void* payload, uint8_t payload_length)
{
    alignas(8) uint8_t datagram[1 + kUniversalHeaderSize + DEOS_MAX_PAYLOAD_LEN];
    std::lock_guard<std::mutex> lock(tx_mutex_);
    const uint8_t seq = tx_seq_.load(std::memory_order_relaxed);
    const uint8_t src = source_node_id_.load(std::memory_order_relaxed);
    const DatagramHeader header{destination, src, priority, DEOS_PROTOCOL_VERSION,
                                msg_class, service, command, seq};
    const auto size = encode_datagram(datagram, sizeof(datagram),
                                     header, payload, payload_length);
    if (size == 0) {
        return false;
    }
    tx_seq_.store(static_cast<uint8_t>(seq + 1u), std::memory_order_relaxed);
    const bool sent = transport.send(datagram, size);
    if (tx_observer_) {
        tx_observer_(header, static_cast<const uint8_t*>(payload), payload_length, sent);
    }
    return sent;
}

bool DeosCodec::decode_frame(const uint8_t* data, size_t length,
                             deos_header_t& out_header,
                             const uint8_t*& out_payload,
                             uint8_t& out_payload_len) const
{
    DatagramHeader header{};
    if (!decode_datagram(data, length, header, out_payload_len)) {
        return false;
    }
    out_header = header;
    out_payload = data + 1 + kUniversalHeaderSize;
    return true;
}

} // namespace deos
