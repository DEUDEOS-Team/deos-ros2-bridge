#pragma once

#include <chrono>
#include <mutex>
#include <atomic>

namespace deos {

/**
 * @brief Safety Watchdog Configuration
 */
struct SafetyConfig {
    std::chrono::milliseconds cmd_vel_timeout{200};
    std::chrono::milliseconds autonomy_timeout{500};
    std::chrono::milliseconds motion_timeout{250};
    bool enable_timeouts{true};
    bool require_external_enables{true};
};

/**
 * @brief Safety Supervisor and Watchdog Monitor (SRP - Single Responsibility Principle)
 * Manages safety timestamps, VCU/ROS enables, external E-Stop latches, and failsafe stops.
 */
class SafetySupervisor {
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    explicit SafetySupervisor(const SafetyConfig& config = SafetyConfig{});

    bool notify_cmd_vel();

    void set_autonomy_enabled(bool enabled);
    void set_motion_enabled(bool enabled);
    void set_external_estop(bool active);

    [[nodiscard]] bool is_motion_permitted() const;

    /**
     * @brief Periodically called watchdog evaluator (edge-triggered true on new stop event)
     */
    bool evaluate_timeouts();

    /**
     * @brief Level-triggered check: returns true whenever powertrain must be held at zero speed
     */
    [[nodiscard]] bool should_hold_stop() const;

    void reset_stopped_flag();

    void set_config(const SafetyConfig& config);
    [[nodiscard]] SafetyConfig config() const;

    [[nodiscard]] bool is_autonomy_enabled() const noexcept { return is_autonomy_enabled_.load(std::memory_order_acquire); }
    [[nodiscard]] bool is_motion_enabled() const noexcept { return is_motion_enabled_.load(std::memory_order_acquire); }
    [[nodiscard]] bool is_external_estop() const noexcept { return external_estop_active_.load(std::memory_order_acquire); }
    [[nodiscard]] bool is_stopped_on_timeout() const noexcept { return vehicle_stopped_on_timeout_.load(std::memory_order_acquire); }

private:
    SafetyConfig config_;
    mutable std::mutex mutex_;

    TimePoint last_cmd_vel_time_;
    TimePoint last_autonomy_enable_time_;
    TimePoint last_motion_enable_time_;

    std::atomic<bool> is_autonomy_enabled_{false};
    std::atomic<bool> is_motion_enabled_{false};
    std::atomic<bool> external_estop_active_{false};
    std::atomic<bool> vehicle_stopped_on_timeout_{true};
};

} // namespace deos
