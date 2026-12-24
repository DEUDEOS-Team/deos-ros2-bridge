#pragma once

#include "deos_ros_bridge/deos_protocol.hpp"
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace deos {

inline int parse_packet_log_mode(const std::string& mode) {
    if (mode == "off") return 0;
    if (mode == "control") return 1;
    if (mode == "all") return 2;
    throw std::invalid_argument("packet_log_mode must be off, control or all");
}

inline bool should_log_packet(int mode, const deos_header_t& header) {
    if (mode == 0) return false;
    const bool imu = header.message_class == DEOS_CLASS_STATUS &&
        header.service == DEOS_SERVICE_IMU;
    const bool heartbeat = header.service == DEOS_SERVICE_SYSTEM &&
        header.command == DEOS_CMD_SYSTEM_HEARTBEAT;
    return mode == 2 || (!imu && !heartbeat);
}

inline std::string format_packet_log(const char* direction, const deos_header_t& h,
                                     const uint8_t* payload, uint8_t length, bool success) {
    std::ostringstream out;
    out << "PACKET " << direction << ' ' << (success ? "OK" : "SEND_FAILED")
        << " src=0x" << std::hex << std::setw(2) << std::setfill('0') << unsigned(h.source)
        << " dst=0x" << std::setw(2) << unsigned(h.destination)
        << " seq=" << std::dec << unsigned(h.sequence)
        << " class=" << deos_class_name(h.message_class)
        << " service=" << deos_service_name(h.service)
        << " cmd=" << deos_command_name(h.service, h.command) << "(0x" << std::hex << std::setw(2) << unsigned(h.command) << ')'
        << " bytes=" << std::dec << unsigned(length) << " payload=";
    for (unsigned i = 0; i < length; ++i) {
        if (i) out << ' ';
        out << std::hex << std::setw(2) << unsigned(payload[i]);
    }
    if (!length) out << '-';
    if (h.service == DEOS_SERVICE_SYSTEM && h.command == DEOS_CMD_SYSTEM_PING) {
        if (h.message_class == DEOS_CLASS_REQUEST && length == 4) {
            const uint32_t id = uint32_t(payload[0]) | (uint32_t(payload[1]) << 8) |
                                (uint32_t(payload[2]) << 16) | (uint32_t(payload[3]) << 24);
            out << " id=" << std::dec << id;
        } else if (h.message_class == DEOS_CLASS_RESPONSE && length == 5) {
            const uint32_t id = uint32_t(payload[1]) | (uint32_t(payload[2]) << 8) |
                                (uint32_t(payload[3]) << 16) | (uint32_t(payload[4]) << 24);
            out << " result=" << std::dec << unsigned(payload[0]) << " id=" << id;
        }
    }
    return out.str();
}

} // namespace deos
