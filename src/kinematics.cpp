#include "deos_ros_bridge/kinematics.hpp"
#include "deos_ros_bridge/deos_protocol.hpp"

#include <algorithm>
#include <cmath>

namespace deos {

AckermannKinematics::AckermannKinematics(double wheelbase,
                                         double max_steering_angle_rad,
                                         double steering_sign,
                                         double steering_gear_ratio,
                                         bool direct_steering_mode)
    : wheelbase_(wheelbase),
      max_steering_angle_rad_(max_steering_angle_rad),
      steering_sign_((steering_sign < 0.0) ? -1.0 : 1.0),
      steering_gear_ratio_(steering_gear_ratio),
      direct_steering_mode_(direct_steering_mode)
{
}

DriveCommand AckermannKinematics::calculate(double linear_x, double angular_z) const noexcept {
    DriveCommand cmd{};
    cmd.gear = DEOS_GEAR_DRIVE;

    if (!std::isfinite(linear_x) || !std::isfinite(angular_z)) {
        return cmd;
    }

    double v = linear_x;
    const double omega = angular_z;
    double wheel_angle_rad = 0.0;

    if (direct_steering_mode_) {
        // Direct steering angle command (angular_z already represents front-wheel radians)
        wheel_angle_rad = omega;
    } else if (std::abs(v) > 0.01) {
        // Standard REP-103 Ackermann Kinematics: tan(delta) = (omega * L) / v
        wheel_angle_rad = std::atan((omega * wheelbase_) / v);
    } else if (std::abs(omega) > 1e-4) {
        // Proportional stationary steering (clamped to max_steering_angle_rad_)
        wheel_angle_rad = omega;
    }

    wheel_angle_rad = std::clamp(wheel_angle_rad, -max_steering_angle_rad_, max_steering_angle_rad_);
    const double actuator_deg =
        (wheel_angle_rad * (180.0 / M_PI)) * steering_sign_ * steering_gear_ratio_;

    uint8_t target_gear = DEOS_GEAR_DRIVE;
    if (v < 0.0) {
        target_gear = DEOS_GEAR_REVERSE;
        v = std::abs(v);
    }

    cmd.speed_mps = v;
    cmd.steering_angle_rad = wheel_angle_rad;
    cmd.steering_angle_deg = actuator_deg;
    cmd.gear = target_gear;

    return cmd;
}

double AckermannKinematics::compute_yaw_rate(double speed_mps, double front_wheel_angle_rad) const noexcept {
    if (!std::isfinite(speed_mps) || !std::isfinite(front_wheel_angle_rad) || wheelbase_ <= 0.05) {
        return 0.0;
    }
    return (speed_mps * std::tan(front_wheel_angle_rad)) / wheelbase_;
}

} // namespace deos
