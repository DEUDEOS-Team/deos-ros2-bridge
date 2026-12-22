#pragma once

#include "deos_ros_bridge/deos_protocol.hpp"
#include "deos_ros_bridge/transport_interface.hpp"

#include <atomic>
#include <mutex>
#include <cstdint>

namespace deos {

/**
 * @brief DEOS Protocol Frame Codec (SRP - Single Responsibility Principle)
 * Handles wire serialization, atomic sequence numbers, UDP encapsulation, and frame validation.
 */
class DeosCodec {
public:
    explicit DeosCodec(uint8_t source_node_id = DEOS_NODE_ROS_BRIDGE);

    bool send_frame(ITransport& transport,
                    uint8_t priority, uint8_t msg_class, uint8_t service,
                    uint8_t destination, uint8_t command,
                    const void* payload, uint8_t payload_length);

    bool decode_frame(const uint8_t* data, size_t length,
                      deos_header_t& out_header,
                      const uint8_t*& out_payload,
                      uint8_t& out_payload_len) const;

    [[nodiscard]] uint8_t current_sequence() const noexcept { return tx_seq_.load(std::memory_order_relaxed); }
    [[nodiscard]] uint8_t source_node_id() const noexcept { return source_node_id_.load(std::memory_order_relaxed); }
    void set_source_node_id(uint8_t id) noexcept { source_node_id_.store(id, std::memory_order_relaxed); }

    // Set once before starting transport threads; reports local send success, not peer ACK.
    using TxObserver = std::function<void(const deos_header_t&, const uint8_t*, uint8_t, bool)>;
    void set_tx_observer(TxObserver observer) { tx_observer_ = std::move(observer); }

private:
    TxObserver tx_observer_;
    std::atomic<uint8_t> source_node_id_;
    std::mutex tx_mutex_;
    std::atomic<uint8_t> tx_seq_{0};
};

} // namespace deos
