#include <iostream>
#include <cassert>
#include <cmath>
#include <limits>
#include <vector>
#include <cstring>
#include <thread>
#include <chrono>

#include "deos_ros_bridge/transport_interface.hpp"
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
void test_motion_cmd_vel_passthrough() {
    std::cout << "[TEST] Running DEOS_SERVICE_MOTION raw cmd_vel passthrough tests... ";
    static_assert(sizeof(deos_motion_cmd_vel_payload) == 4, "CMD_VEL payload must be 4 bytes");
    static_assert(sizeof(deos_motion_linear_vel_payload) == 4, "SET_LINEAR_VEL payload must be 4 bytes");
    static_assert(sizeof(deos_motion_angular_vel_payload) == 2, "SET_ANGULAR_VEL payload must be 2 bytes");
    static_assert(sizeof(deos_motion_steering_angle_payload) == 4, "SET_STEERING_ANGLE payload must be 4 bytes");
    static_assert(sizeof(deos_motion_brake_payload) == 4, "SET_BRAKE payload must be 4 bytes");

    auto to_milli_i16 = [](double val) -> int16_t {
        if (!std::isfinite(val)) return 0;
        const double scaled = std::round(val * 1000.0);
        if (scaled > 32767.0) return 32767;
        if (scaled < -32768.0) return -32768;
        return static_cast<int16_t>(scaled);
    };

    // Forward + left turn (3-decimal fixed-point, zero kinematic conversion)
    deos_motion_cmd_vel_payload fwd{to_milli_i16(2.345), to_milli_i16(0.612)};
    assert(fwd.linear_x == 2345);
    assert(fwd.angular_z == 612);

    // Reverse + right turn (signed negative values, no SET_GEAR needed)
    deos_motion_cmd_vel_payload rev{to_milli_i16(-1.500), to_milli_i16(-0.425)};
    assert(rev.linear_x == -1500);
    assert(rev.angular_z == -425);

    // Saturation & non-finite guards
    assert(to_milli_i16(50.0) == 32767);
    assert(to_milli_i16(-50.0) == -32768);
    assert(to_milli_i16(std::numeric_limits<double>::quiet_NaN()) == 0);
    assert(to_milli_i16(std::numeric_limits<double>::infinity()) == 0);

    // Service & command name helpers
    assert(std::string(deos_service_name(DEOS_SERVICE_MOTION)) == "MOTION");
    assert(std::string(deos_command_name(DEOS_SERVICE_MOTION, DEOS_CMD_MOTION_CMD_VEL)) == "CMD_VEL");
    assert(std::string(deos_command_name(DEOS_SERVICE_MOTION, DEOS_CMD_MOTION_BRAKE)) == "BRAKE");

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

    deos_motion_cmd_vel_payload pl{1500, -350};
    bool ok = codec.send_frame(mock, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_SETPOINT,
                               DEOS_SERVICE_MOTION, DEOS_NODE_CAN_BROADCAST,
                               DEOS_CMD_MOTION_CMD_VEL, &pl, sizeof(pl));

    assert(ok);
    assert(mock.sent_packets.size() == 1);
    const auto& pkt = mock.sent_packets[0];

    // Total length: 1 + 9 + 4 = 14 bytes
    assert(pkt.size() == 14);
    assert(pkt[0] == 13 && pkt[1] == DEOS_NODE_CAN_BROADCAST && pkt[9] == 4);

    // Decode frame
    deos_header_t hdr;
    const uint8_t* payload_ptr = nullptr;
    uint8_t payload_len = 0;
    bool valid = codec.decode_frame(pkt.data(), pkt.size(), hdr, payload_ptr, payload_len);
    assert(valid);
    assert(hdr.version == DEOS_PROTOCOL_VERSION);
    assert(hdr.version == 0x20);
    assert(hdr.message_class == DEOS_CLASS_SETPOINT);
    assert(hdr.service == DEOS_SERVICE_MOTION);
    assert(hdr.command == DEOS_CMD_MOTION_CMD_VEL);
    assert(hdr.source == DEOS_NODE_ROS_BRIDGE);
    assert(hdr.destination == DEOS_NODE_CAN_BROADCAST);
    assert(payload_len == sizeof(deos_motion_cmd_vel_payload));
    deos_motion_cmd_vel_payload decoded{};
    std::memcpy(&decoded, payload_ptr, sizeof(decoded));
    assert(decoded.linear_x == 1500);
    assert(decoded.angular_z == -350);

    // Reject legacy v1.2 (0x12) frame
    auto legacy_pkt = pkt;
    legacy_pkt[1 + DEOS_UF_VER_OFFSET] = 0x12;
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
    hdr.service = DEOS_SERVICE_IMU;
    hdr.command = DEOS_CMD_IMU_ALL_DATA;
    assert(!deos::should_log_packet(0, hdr));
    assert(!deos::should_log_packet(1, hdr));
    assert(deos::should_log_packet(2, hdr));
    hdr.service = DEOS_SERVICE_SYSTEM;
    hdr.command = DEOS_CMD_SYSTEM_HEARTBEAT;
    assert(!deos::should_log_packet(1, hdr));
    hdr.message_class = DEOS_CLASS_RESPONSE;
    hdr.command = DEOS_CMD_SYSTEM_PING;
    assert(deos::should_log_packet(1, hdr));
    const uint8_t bytes[] = {0x00, 0x01, 0x00, 0x00, 0x00};
    const auto line = deos::format_packet_log("RX", hdr, bytes, sizeof(bytes), true);
    assert(line.find("PACKET RX OK") != std::string::npos);
    assert(line.find("PING") != std::string::npos);
    assert(line.find("id=1") != std::string::npos);
    // Failed sends must never be logged as successful sends.
    unsigned observed = 0;
    codec.set_tx_observer([&](const deos_header_t& h, const uint8_t* p, uint8_t n, bool sent) {
        assert(h.service == DEOS_SERVICE_MOTION && h.command == DEOS_CMD_MOTION_CMD_VEL && n == sizeof(pl));
        deos_motion_cmd_vel_payload obs{};
        std::memcpy(&obs, p, sizeof(obs));
        assert(obs.linear_x == 1500 && obs.angular_z == -350 && !sent);
        assert(deos::format_packet_log("TX", h, p, n, sent).find("SEND_FAILED") != std::string::npos);
        ++observed;
    });
    mock.send_success = false;
    assert(!codec.send_frame(mock, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_SETPOINT,
                            DEOS_SERVICE_MOTION, DEOS_NODE_CAN_BROADCAST,
                            DEOS_CMD_MOTION_CMD_VEL, &pl, sizeof(pl)));
    assert(observed == 1);

    std::cout << "PASSED\n";
}

void test_dispatcher() {
    std::cout << "[TEST] Running DeosMessageDispatcher tests... ";
    deos::DeosMessageDispatcher dispatcher(DEOS_NODE_ROS_BRIDGE);

    bool ping_called = false;
    dispatcher.register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_PING,
        [&ping_called](const deos_header_t&, const uint8_t*, uint8_t) {
            ping_called = true;
        });

    deos_header_t hdr{};
    hdr.destination = DEOS_NODE_ROS_BRIDGE;
    hdr.message_class = DEOS_CLASS_REQUEST;
    hdr.service = DEOS_SERVICE_SYSTEM;
    hdr.command = DEOS_CMD_SYSTEM_PING;

    bool handled = dispatcher.dispatch(hdr, nullptr, 0);
    assert(handled);
    assert(ping_called);

    hdr.message_class = DEOS_CLASS_COMMAND;
    assert(!dispatcher.dispatch(hdr, nullptr, 0));
    hdr.message_class = DEOS_CLASS_REQUEST;

    // Unhandled command
    hdr.command = 0xFE;
    assert(!dispatcher.dispatch(hdr, nullptr, 0));

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "\n========================================\n";
    std::cout << "   DEOS ADVANCED OOP UNIT TEST SUITE    \n";
    std::cout << "========================================\n";

    test_motion_cmd_vel_passthrough();
    test_safety_supervisor();
    test_codec_and_mock_transport();
    test_dispatcher();

    std::cout << "========================================\n";
    std::cout << "   ALL ADVANCED OOP TESTS PASSED (4/4)  \n";
    std::cout << "========================================\n\n";
    return 0;
}
