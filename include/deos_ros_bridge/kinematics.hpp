#pragma once

#include <cstdint>
#include <cmath>

namespace deos {

/**
 * @brief Output command resulting from Ackermann Kinematics computation
 */
struct DriveCommand {
    double speed_mps{0.0};              ///< Non-negative linear speed in m/s
    double steering_angle_rad{0.0};     ///< Front wheel steering angle in radians (REP-103: + = Left)
    double steering_angle_deg{0.0};     ///< Actuator steering angle in degrees (scaled by sign & ratio)
    uint8_t gear{1};                    ///< Traction Gear (0:N, 1:D, 2:R, 3:P)
};

/**
 * @brief Ackermann Vehicle Kinematics Calculator (SRP - Single Responsibility Principle)
 * Converts Twist (linear velocity v, yaw rate omega) to front wheel steering angle & traction gear.
 */
class AckermannKinematics {
public:
    AckermannKinematics(double wheelbase = 2.0,
                        double max_steering_angle_rad = 0.60,
                        double steering_sign = 1.0,
                        double steering_gear_ratio = 1.0,
                        bool direct_steering_mode = false);

    [[nodiscard]] DriveCommand calculate(double linear_x, double angular_z) const noexcept;

    /**
     * @brief Forward Ackermann yaw-rate from measured wheel speed and front wheel angle (rad)
     */
    [[nodiscard]] double compute_yaw_rate(double speed_mps, double front_wheel_angle_rad) const noexcept;

    [[nodiscard]] double wheelbase() const noexcept { return wheelbase_; }
    void set_wheelbase(double wb) noexcept { wheelbase_ = wb; }

    [[nodiscard]] double max_steering_angle_rad() const noexcept { return max_steering_angle_rad_; }
    void set_max_steering_angle_rad(double max_rad) noexcept { max_steering_angle_rad_ = max_rad; }

    [[nodiscard]] double steering_sign() const noexcept { return steering_sign_; }
    void set_steering_sign(double sign) noexcept { steering_sign_ = (sign < 0.0) ? -1.0 : 1.0; }

    [[nodiscard]] double steering_gear_ratio() const noexcept { return steering_gear_ratio_; }
    void set_steering_gear_ratio(double ratio) noexcept { steering_gear_ratio_ = ratio; }

    [[nodiscard]] bool direct_steering_mode() const noexcept { return direct_steering_mode_; }
    void set_direct_steering_mode(bool enabled) noexcept { direct_steering_mode_ = enabled; }

private:
    double wheelbase_;
    double max_steering_angle_rad_;
    double steering_sign_;
    double steering_gear_ratio_;
    bool direct_steering_mode_;
};

} // namespace deos
