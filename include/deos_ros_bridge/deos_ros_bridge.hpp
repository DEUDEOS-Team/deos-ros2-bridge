#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "deos_ros_bridge/deos_protocol.hpp"
#include "deos_ros_bridge/transport_interface.hpp"
#include "deos_ros_bridge/udp_transport.hpp"
#include "deos_ros_bridge/safety_supervisor.hpp"
#include "deos_ros_bridge/deos_codec.hpp"
#include "deos_ros_bridge/message_dispatcher.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

class DeosRosBridge : public rclcpp::Node
{
public:
    DeosRosBridge();

    explicit DeosRosBridge(std::shared_ptr<deos::ITransport> transport);

    ~DeosRosBridge() override;

private:
    // ROS 2 Subscribers Callbacks (ROS 2 -> Vehicle)
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void autonomy_enable_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void motion_enable_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void safety_estop_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void failsafe_estop_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void set_state_callback(const std_msgs::msg::UInt8::SharedPtr msg);
    void autonomy_heartbeat_callback(const std_msgs::msg::Empty::SharedPtr msg);

    // Lighting Subscriptions
    void signals_right_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void signals_left_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void signals_hazard_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void lights_brake_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void lights_headlight_callback(const std_msgs::msg::Bool::SharedPtr msg);

    // ROS 2 Publishers (Vehicle -> ROS 2)
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr speed_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steering_angle_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr vehicle_twist_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr system_state_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hw_motion_enable_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hw_autonomy_enable_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr bms_voltage_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr bms_soc_pub_;

    // ROS 2 Subscribers
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr autonomy_enable_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motion_enable_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr safety_estop_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr failsafe_estop_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr set_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr autonomy_heartbeat_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr signals_right_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr signals_left_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr signals_hazard_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lights_brake_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lights_headlight_sub_;

    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr lighting_response_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr pong_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr ping_sub_;
    std::mutex ping_mutex_;
    std::optional<uint32_t> pending_ping_;
    std::chrono::steady_clock::time_point ping_deadline_;

    // Timers
    rclcpp::TimerBase::SharedPtr timeout_timer_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;

    // Core Domain Objects
    std::shared_ptr<deos::ITransport> transport_;
    std::unique_ptr<deos::SafetySupervisor> safety_;
    std::unique_ptr<deos::DeosCodec> codec_;
    std::unique_ptr<deos::DeosMessageDispatcher> dispatcher_;

    // Background Thread & State
    std::atomic<int> packet_log_mode_{0};
    std::thread rx_thread_;
    std::atomic<bool> running_{true};
    std::string imu_frame_id_{"imu_link"};
    std::string base_frame_id_{"base_link"};

    // Control & Actuator Parameters
    std::atomic<double> emergency_decel_mps2_{3.00};
    std::atomic<int> imu_interval_ms_{20};
    std::atomic<int> vcu_heartbeat_timeout_ms_{1000};
    std::atomic<bool> require_autonomy_heartbeat_{true};
    std::atomic<int> autonomy_heartbeat_min_period_ms_{50};
    std::atomic<bool> vcu_drives_enables_{true};
    std::atomic<bool> command_brake_on_estop_{true};
    std::atomic<int> override_autonomy_enable_{-1};
    std::atomic<int> override_motion_enable_{-1};

    // Cached VCU / Telemetry / Gear / Lighting / IMU Orientation State
    std::mutex state_mutex_;
    uint8_t vcu_state_{0};
    std::chrono::steady_clock::time_point last_vcu_heartbeat_time_{};
    bool has_vcu_heartbeat_{false};

    std::mutex hb_mutex_;
    std::chrono::steady_clock::time_point last_forwarded_hb_time_{};

    std::atomic<bool> safety_estop_flag_{false};
    std::atomic<bool> failsafe_estop_flag_{false};

    bool brake_engaged_{false};
    std::array<std::optional<bool>, 8> last_light_state_{};

    std::atomic<bool> imu_sub_acknowledged_{false};
    std::atomic<bool> imu_sub_rejected_{false};
    std::chrono::steady_clock::time_point last_imu_rx_time_{};
    std::chrono::steady_clock::time_point last_steering_rx_time_{};
    std::chrono::steady_clock::time_point last_traction_rx_time_{};
    std::chrono::steady_clock::time_point last_bms_rx_time_{};

    // IMU Orientation Estimator (gyro Z yaw + complementary roll/pitch)
    std::mutex imu_mutex_;
    double imu_yaw_rad_{0.0};
    double imu_roll_rad_{0.0};
    double imu_pitch_rad_{0.0};
    std::chrono::steady_clock::time_point last_imu_sample_time_{};
    bool imu_time_initialized_{false};

    // Vehicle Twist Telemetry State (measured directly from ECUs, no kinematics)
    std::atomic<float> latest_speed_mps_{0.0f};
    std::atomic<float> latest_yaw_rate_rad_s_{0.0f};

    // Dynamic Parameter Reconfiguration Handle
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    // Helper Methods
    void init_node();
    void init_handlers();
    void check_timeouts();
    void heartbeat_tick();
    void send_stm32_heartbeat();
    void publish_vcu_enables();
    void command_emergency_stop();
    void update_estop_latch();
    void send_imu_subscription();
    void send_telemetry_subscription(uint8_t dest_node, uint8_t service,
                                     uint8_t command, uint16_t interval_ms);
    void send_vehicle_subscriptions();
    void send_ping(uint32_t id);
    void log_packet(const char* direction, const deos_header_t& header,
                    const uint8_t* payload, uint8_t length, bool success = true);
    void handle_incoming_data(const uint8_t* data, size_t length);
    void set_light_state(uint8_t light_id, bool enable, bool force_send = false);
    void publish_vehicle_twist();
};
