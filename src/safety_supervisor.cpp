#include "deos_ros_bridge/safety_supervisor.hpp"

namespace deos {

SafetySupervisor::SafetySupervisor(const SafetyConfig& config)
    : config_(config),
      last_cmd_vel_time_(Clock::now()),
      last_autonomy_enable_time_(Clock::now()),
      last_motion_enable_time_(Clock::now()),
      is_autonomy_enabled_(false),
      is_motion_enabled_(false),
      external_estop_active_(false),
      vehicle_stopped_on_timeout_(true)
{
}

bool SafetySupervisor::notify_cmd_vel() {
    std::lock_guard<std::mutex> lock(mutex_);
    last_cmd_vel_time_ = Clock::now();

    if (external_estop_active_.load(std::memory_order_acquire)) {
        return false;
    }

    if (config_.enable_timeouts && config_.require_external_enables &&
        (!is_autonomy_enabled_.load(std::memory_order_acquire) ||
         !is_motion_enabled_.load(std::memory_order_acquire))) {
        return false;
    }

    vehicle_stopped_on_timeout_.store(false, std::memory_order_release);
    return true;
}

void SafetySupervisor::set_autonomy_enabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_autonomy_enable_time_ = Clock::now();
    is_autonomy_enabled_.store(enabled, std::memory_order_release);
}

void SafetySupervisor::set_motion_enabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_motion_enable_time_ = Clock::now();
    is_motion_enabled_.store(enabled, std::memory_order_release);
}

void SafetySupervisor::set_external_estop(bool active) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool prev = external_estop_active_.exchange(active, std::memory_order_acq_rel);
    if (active && !prev) {
        // Arm immediate edge-triggered stop notification on next check_timeouts() as well
        vehicle_stopped_on_timeout_.store(false, std::memory_order_release);
    }
}

bool SafetySupervisor::is_motion_permitted() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (external_estop_active_.load(std::memory_order_acquire)) {
        return false;
    }
    if (!config_.enable_timeouts || !config_.require_external_enables) {
        return true;
    }
    return is_autonomy_enabled_.load(std::memory_order_acquire) &&
           is_motion_enabled_.load(std::memory_order_acquire);
}

bool SafetySupervisor::evaluate_timeouts() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!config_.enable_timeouts && !external_estop_active_.load(std::memory_order_acquire)) {
        return false;
    }

    const auto now = Clock::now();
    const bool cmd_vel_expired =
        config_.enable_timeouts && ((now - last_cmd_vel_time_) > config_.cmd_vel_timeout);

    if (config_.enable_timeouts && config_.require_external_enables) {
        if ((now - last_autonomy_enable_time_) > config_.autonomy_timeout) {
            is_autonomy_enabled_.store(false, std::memory_order_release);
        }
        if ((now - last_motion_enable_time_) > config_.motion_timeout) {
            is_motion_enabled_.store(false, std::memory_order_release);
        }
    }

    const bool enables_dropped =
        config_.enable_timeouts && config_.require_external_enables &&
        (!is_autonomy_enabled_.load(std::memory_order_acquire) ||
         !is_motion_enabled_.load(std::memory_order_acquire));

    const bool must_stop =
        external_estop_active_.load(std::memory_order_acquire) || cmd_vel_expired || enables_dropped;

    if (must_stop && !vehicle_stopped_on_timeout_.load(std::memory_order_acquire)) {
        vehicle_stopped_on_timeout_.store(true, std::memory_order_release);
        return true;
    }

    return false;
}

bool SafetySupervisor::should_hold_stop() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (external_estop_active_.load(std::memory_order_acquire)) {
        return true;
    }
    if (!config_.enable_timeouts) {
        return false;
    }
    const auto now = Clock::now();
    if ((now - last_cmd_vel_time_) > config_.cmd_vel_timeout) {
        return true;
    }
    if (config_.require_external_enables &&
        (!is_autonomy_enabled_.load(std::memory_order_acquire) ||
         !is_motion_enabled_.load(std::memory_order_acquire))) {
        return true;
    }
    return false;
}

void SafetySupervisor::reset_stopped_flag() {
    vehicle_stopped_on_timeout_.store(false, std::memory_order_release);
}

void SafetySupervisor::set_config(const SafetyConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_ = config;
}

SafetyConfig SafetySupervisor::config() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
}

} // namespace deos
