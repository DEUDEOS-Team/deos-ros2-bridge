#include <iostream>
#include <cassert>
#include <cmath>
#include <limits>
#include <vector>
#include <cstring>
#include <thread>
#include <chrono>

#include "deos_ros_bridge/transport_interface.hpp"
#include "deos_ros_bridge/kinematics.hpp"
#include "deos_ros_bridge/safety_supervisor.hpp"
#include "deos_ros_bridge/deos_codec.hpp"
#include "deos_ros_bridge/message_dispatcher.hpp"
#include "deos_ros_bridge/packet_log.hpp"

// =====================================================================
// Mock Transport (Proves DIP & Mockability)
// =====================================================================
class MockTransport : public deos::ITransport {
public:
    std::vector<std::vector<uint8_t>> sent_packets;
    bool send_success = true;

    bool send(const void* data, size_t length) override {
        const auto* ptr = static_cast<const uint8_t*>(data);
        sent_packets.emplace_back(ptr, ptr + length);
        return send_success;
    }

    bool send_iovec(const struct iovec* iov, size_t iovcnt) override {
        std::vector<uint8_t> packet;
        for (size_t i = 0; i < iovcnt; ++i) {
            const auto* ptr = static_cast<const uint8_t*>(iov[i].iov_base);
            packet.insert(packet.end(), ptr, ptr + iov[i].iov_len);
        }
        sent_packets.push_back(std::move(packet));
        return true;
    }

    void poll(int /*timeout_ms*/) override {}
    void set_rx_callback(RxCallback cb) override { rx_cb_ = cb; }
    void close() override { open_ = false; }
    bool is_open() const override { return open_; }

    void simulate_rx(const uint8_t* data, size_t len) {
        if (rx_cb_) rx_cb_(data, len);
    }

private:
    bool open_{true};
    RxCallback rx_cb_;
};

// =====================================================================
// Tests
// =====================================================================
void test_kinematics() {
    std::cout << "[TEST] Running AckermannKinematics tests... ";
    deos::AckermannKinematics kin(2.0, 0.60, 1.0, 1.0, false);

    // Forward drive
    auto cmd1 = kin.calculate(2.0, 0.0);
    assert(cmd1.gear == DEOS_GEAR_DRIVE);
    assert(cmd1.speed_mps == 2.0);
    assert(std::abs(cmd1.steering_angle_rad) < 1e-4);

    // Reverse drive
    auto cmd2 = kin.calculate(-1.5, 0.0);
    assert(cmd2.gear == DEOS_GEAR_REVERSE);
    assert(cmd2.speed_mps == 1.5);

    // Stationary turning (clamped to 0.60 rad, proportional below 0.60 rad)
    auto cmd3 = kin.calculate(0.0, 1.0);
    assert(std::abs(cmd3.steering_angle_rad - 0.60) < 1e-6);
    auto cmd3_gentle = kin.calculate(0.0, 0.25);
    assert(std::abs(cmd3_gentle.steering_angle_rad - 0.25) < 1e-6);

    // Inverse-forward Ackermann consistency (zero low-speed saturation)
    const double target_delta = 0.15;
    const double v_slow = 0.25;
    const double omega = kin.compute_yaw_rate(v_slow, target_delta);
    auto cmd4 = kin.calculate(v_slow, omega);
    assert(std::abs(cmd4.steering_angle_rad - target_delta) < 1e-6);

    // Non-finite input guard
    auto cmd_nan = kin.calculate(std::numeric_limits<double>::quiet_NaN(), 0.5);
    assert(cmd_nan.speed_mps == 0.0 && cmd_nan.steering_angle_rad == 0.0);

    std::cout << "PASSED\n";
}

void test_safety_supervisor() {
    std::cout << "[TEST] Running SafetySupervisor tests... ";
    deos::SafetyConfig cfg;
    cfg.cmd_vel_timeout = std::chrono::milliseconds(50);
    cfg.autonomy_timeout = std::chrono::milliseconds(50);
    cfg.motion_timeout = std::chrono::milliseconds(50);
    cfg.enable_timeouts = true;

    deos::SafetySupervisor supervisor(cfg);

    // Initially disabled
    assert(!supervisor.is_motion_permitted());
    assert(!supervisor.notify_cmd_vel());

    // Enable both
    supervisor.set_autonomy_enabled(true);
    supervisor.set_motion_enabled(true);
    assert(supervisor.is_motion_permitted());
    assert(supervisor.notify_cmd_vel());

    // External E-Stop immediately blocks motion and arms hold
    supervisor.set_external_estop(true);
    assert(!supervisor.is_motion_permitted());
    assert(supervisor.should_hold_stop());
    assert(supervisor.evaluate_timeouts());
    supervisor.set_external_estop(false);

    // Re-enable and wait for timeout
    supervisor.set_autonomy_enabled(true);
    supervisor.set_motion_enabled(true);
    assert(supervisor.notify_cmd_vel());
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    assert(supervisor.evaluate_timeouts());  // Edge trigger
    assert(!supervisor.evaluate_timeouts()); // Edge already fired
    assert(supervisor.should_hold_stop());   // Level hold remains active for UDP re-assertion

    std::cout << "PASSED\n";
}

void test_codec_and_mock_transport() {
    std::cout << "[TEST] Running DeosCodec & MockTransport tests... ";
    MockTransport mock;
    deos::DeosCodec codec(DEOS_NODE_ROS_BRIDGE);

    deos_traction_gear_payload pl{DEOS_GEAR_DRIVE};
    bool ok = codec.send_frame(mock, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_COMMAND,
                               DEOS_SERVICE_TRACTION, DEOS_NODE_TRACTION,
                               DEOS_CMD_TRACTION_SET_GEAR, &pl, sizeof(pl));

    assert(ok);
    assert(mock.sent_packets.size() == 1);
    const auto& pkt = mock.sent_packets[0];

    // Total length: 1 + 9 + 1 = 11 bytes
    assert(pkt.size() == 11);
    assert(pkt[0] == 10 && pkt[1] == DEOS_NODE_TRACTION && pkt[9] == 1);

    // Decode frame
    deos_header_t hdr;
    const uint8_t* payload_ptr = nullptr;
    uint8_t payload_len = 0;
    bool valid = codec.decode_frame(pkt.data(), pkt.size(), hdr, payload_ptr, payload_len);
    assert(valid);
    assert(hdr.version == DEOS_PROTOCOL_VERSION);
    assert(hdr.version == 0x12);
    assert(hdr.service == DEOS_SERVICE_TRACTION);
    assert(hdr.command == DEOS_CMD_TRACTION_SET_GEAR);
    assert(hdr.source == DEOS_NODE_ROS_BRIDGE);
    assert(payload_len == 1);
    assert(payload_ptr[0] == DEOS_GEAR_DRIVE);

    // Reject legacy v1.1 (0x11) frame
    auto legacy_pkt = pkt;
    legacy_pkt[1 + DEOS_UF_VER_OFFSET] = 0x11;
    assert(!codec.decode_frame(legacy_pkt.data(), legacy_pkt.size(), hdr, payload_ptr, payload_len));

    // Reject frame with trailing byte
    auto trailing_pkt = pkt;
    trailing_pkt[0] = static_cast<uint8_t>(trailing_pkt[0] + 1);
    trailing_pkt.push_back(0x00);
    assert(!codec.decode_frame(trailing_pkt.data(), trailing_pkt.size(), hdr, payload_ptr, payload_len));

    // Logging is opt-in; control excludes only IMU samples and heartbeats.
    assert(deos::parse_packet_log_mode("off") == 0);
    assert(deos::parse_packet_log_mode("control") == 1);
    assert(deos::parse_packet_log_mode("all") == 2);
    try { deos::parse_packet_log_mode("invalid"); assert(false); }
    catch (const std::invalid_argument&) {}
    hdr.message_class = DEOS_CLASS_STATUS;
    hdr.service = DEOS_SERVICE_SENSORS;
    hdr.command = DEOS_CMD_SENSOR_IMU_DATA;
    assert(!deos::should_log_packet(0, hdr));
    assert(!deos::should_log_packet(1, hdr));
    assert(deos::should_log_packet(2, hdr));
    hdr.service = DEOS_SERVICE_SYSTEM;
    hdr.command = DEOS_CMD_SYSTEM_HEARTBEAT;
    assert(!deos::should_log_packet(1, hdr));
    hdr.command = DEOS_CMD_SYSTEM_PONG;
    assert(deos::should_log_packet(1, hdr));
    const uint8_t bytes[] = {0x00, 0xff};
    const auto line = deos::format_packet_log("RX", hdr, bytes, sizeof(bytes), true);
    assert(line.find("PACKET RX OK") != std::string::npos);
    assert(line.find("PONG") != std::string::npos);
    assert(line.find("payload=00 ff") != std::string::npos);
    // Failed sends must never be logged as successful sends.
    unsigned observed = 0;
    codec.set_tx_observer([&](const deos_header_t& h, const uint8_t* p, uint8_t n, bool sent) {
        assert(h.command == DEOS_CMD_TRACTION_SET_GEAR && n == sizeof(pl));
        assert(p[0] == DEOS_GEAR_DRIVE && !sent);
        assert(deos::format_packet_log("TX", h, p, n, sent).find("SEND_FAILED") != std::string::npos);
        ++observed;
    });
    mock.send_success = false;
    assert(!codec.send_frame(mock, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_COMMAND,
                            DEOS_SERVICE_TRACTION, DEOS_NODE_TRACTION,
                            DEOS_CMD_TRACTION_SET_GEAR, &pl, sizeof(pl)));
    assert(observed == 1);

    std::cout << "PASSED\n";
}

void test_dispatcher() {
    std::cout << "[TEST] Running DeosMessageDispatcher tests... ";
    deos::DeosMessageDispatcher dispatcher(DEOS_NODE_ROS_BRIDGE);

    bool ping_called = false;
    dispatcher.register_handler(DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_PING,
        [&ping_called](const deos_header_t&, const uint8_t*, uint8_t) {
            ping_called = true;
        });

    deos_header_t hdr{};
    hdr.destination = DEOS_NODE_ROS_BRIDGE;
    hdr.message_class = DEOS_CLASS_NETWORK;
    hdr.service = DEOS_SERVICE_SYSTEM;
    hdr.command = DEOS_CMD_SYSTEM_PING;

    bool handled = dispatcher.dispatch(hdr, nullptr, 0);
    assert(handled);
    assert(ping_called);

    hdr.message_class = DEOS_CLASS_COMMAND;
    assert(!dispatcher.dispatch(hdr, nullptr, 0));
    hdr.message_class = DEOS_CLASS_NETWORK;

    // Unhandled command
    hdr.command = 0xFE;
    assert(!dispatcher.dispatch(hdr, nullptr, 0));

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "\n========================================\n";
    std::cout << "   DEOS ADVANCED OOP UNIT TEST SUITE    \n";
    std::cout << "========================================\n";

    test_kinematics();
    test_safety_supervisor();
    test_codec_and_mock_transport();
    test_dispatcher();

    std::cout << "========================================\n";
    std::cout << "   ALL ADVANCED OOP TESTS PASSED (4/4)  \n";
    std::cout << "========================================\n\n";
    return 0;
}
