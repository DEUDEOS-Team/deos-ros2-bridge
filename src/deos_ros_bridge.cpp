#include "deos_ros_bridge/deos_ros_bridge.hpp"

#include "universal_frame.hpp"
#include "deos_ros_bridge/packet_log.hpp"

#include <deos/deos_codec.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace std::chrono_literals;

namespace {

constexpr uint8_t kVcuStateReady = 0x02;
constexpr uint8_t kVcuStateActive = 0x03;
constexpr uint8_t kDeosServiceBrake = 0x03;
constexpr uint8_t kDeosNodeBrake = 0x12;
constexpr uint8_t kDeosCmdBrakeSetTarget = 0x01;

[[nodiscard]] std::string trim_root(std::string raw) {
    while (!raw.empty() && (raw.back() == '/' || raw.back() == ' ')) {
        raw.pop_back();
    }
    return raw;
}

}  // namespace

DeosRosBridge::DeosRosBridge()
    : Node("deos_ros_bridge"),
      transport_(nullptr)
{
    init_node();
}

DeosRosBridge::DeosRosBridge(std::shared_ptr<deos::ITransport> transport)
    : Node("deos_ros_bridge"),
      transport_(std::move(transport))
{
    init_node();
}

DeosRosBridge::~DeosRosBridge()
{
    running_.store(false, std::memory_order_release);
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    if (transport_) {
        transport_->close();
    }
    RCLCPP_INFO(this->get_logger(), "DEOS ROS 2 Bridge Node shut down cleanly.");
}

void DeosRosBridge::init_node()
{
    // -----------------------------------------------------------------
    // 1. Declare and Load ROS 2 Parameters
    // -----------------------------------------------------------------
    const auto deos_root_raw = this->declare_parameter<std::string>("deos_root", "/deos");
    const std::string root = trim_root(deos_root_raw);
    const bool use_deos_ns = !root.empty();
    const auto topic_or = [&](const std::string& deos_subpath, const std::string& standalone_path) {
        return use_deos_ns ? (root + deos_subpath) : standalone_path;
    };

    this->declare_parameter<double>("wheelbase", 2.0);
    this->declare_parameter<double>("max_steering_angle_rad", 0.60);
    this->declare_parameter<double>("steering_sign", 1.0);          // +1.0: REP-103 (+ = Left), -1.0: (+ = Right)
    this->declare_parameter<double>("steering_gear_ratio", 1.0);    // 1.0: front-wheel angle
    this->declare_parameter<bool>("direct_steering_mode", false);
    this->declare_parameter<double>("target_accel_mps2", 1.50);
    this->declare_parameter<double>("emergency_decel_mps2", 3.00);
    this->declare_parameter<double>("steering_rate_deg_s", 90.0);

    packet_log_mode_.store(deos::parse_packet_log_mode(
        this->declare_parameter<std::string>("packet_log_mode", "off")));
    this->declare_parameter<std::string>("udp_interface", "eth0");
    this->declare_parameter<std::string>("udp_remote_ip", "192.168.1.10");
    this->declare_parameter<int>("udp_remote_port", 5001);
    this->declare_parameter<int>("imu_interval_ms", 20);
    this->declare_parameter<int>("heartbeat_interval_ms", 500);
    this->declare_parameter<bool>("require_autonomy_heartbeat", true);
    this->declare_parameter<int>("autonomy_heartbeat_min_period_ms", 50);
    this->declare_parameter<int>("vcu_heartbeat_timeout_ms", 1000);
    this->declare_parameter<int>("cmd_vel_timeout_ms", 200);
    this->declare_parameter<int>("autonomy_timeout_ms", 500);
    this->declare_parameter<int>("motion_timeout_ms", 250);
    this->declare_parameter<bool>("enable_safety_timeouts", true);
    this->declare_parameter<bool>("vcu_drives_enables", use_deos_ns);
    this->declare_parameter<bool>("command_brake_on_estop", true);
    this->declare_parameter<int>("override_autonomy_enable", -1);   // -1: VCU state, 0: false, 1: true
    this->declare_parameter<int>("override_motion_enable", -1);     // -1: VCU state, 0: false, 1: true
    this->declare_parameter<int>("node_id", DEOS_NODE_ROS_BRIDGE);
    this->declare_parameter<std::string>("imu_frame_id", "imu_link");
    this->declare_parameter<std::string>("base_frame_id", "base_link");

    // Configurable Topic Names (derived from deos_root by default)
    const auto cmd_vel_topic = this->declare_parameter<std::string>(
        "cmd_vel_topic", topic_or("/control/cmd_vel", "/cmd_vel"));
    const auto hw_motion_topic = this->declare_parameter<std::string>(
        "motion_enable_topic", topic_or("/hardware/motion_enable", "/vehicle/motion_enable"));
    const auto hw_autonomy_topic = this->declare_parameter<std::string>(
        "autonomy_enable_topic", topic_or("/hardware/autonomy_enable", "/vehicle/autonomy_enable"));
    const auto safety_estop_topic = this->declare_parameter<std::string>(
        "safety_emergency_stop_topic", topic_or("/safety/emergency_stop", "/safety/emergency_stop"));
    const auto failsafe_estop_topic = this->declare_parameter<std::string>(
        "failsafe_emergency_stop_topic", topic_or("/failsafe/out/emergency_stop", "/failsafe/out/emergency_stop"));
    const auto set_state_topic = this->declare_parameter<std::string>(
        "set_state_topic", topic_or("/hardware/set_state", "/vehicle/set_state"));
    const auto vehicle_heartbeat_topic = this->declare_parameter<std::string>(
        "vehicle_heartbeat_topic", topic_or("/vehicle/heartbeat", "/vehicle/heartbeat"));

    const auto sig_left_topic = this->declare_parameter<std::string>(
        "signals_left_topic", topic_or("/actuators/signals/left", "/vehicle/signals/left"));
    const auto sig_right_topic = this->declare_parameter<std::string>(
        "signals_right_topic", topic_or("/actuators/signals/right", "/vehicle/signals/right"));
    const auto sig_hazard_topic = this->declare_parameter<std::string>(
        "signals_hazard_topic", topic_or("/actuators/signals/hazard", "/vehicle/signals/hazard"));
    const auto light_brake_topic = this->declare_parameter<std::string>(
        "lights_brake_topic", topic_or("/actuators/lights/brake", "/vehicle/lights/brake"));
    const auto light_headlight_topic = this->declare_parameter<std::string>(
        "lights_headlight_topic", topic_or("/actuators/lights/headlight", "/vehicle/lights/headlight"));

    const auto imu_topic = this->declare_parameter<std::string>(
        "imu_topic", topic_or("/sensors/imu/data", "/sensors/imu/data"));
    const auto speed_topic = this->declare_parameter<std::string>(
        "speed_topic", topic_or("/vehicle/state/speed", "/vehicle/state/speed"));
    const auto steering_topic = this->declare_parameter<std::string>(
        "steering_angle_topic", topic_or("/vehicle/state/steering_angle", "/vehicle/state/steering_angle"));
    const auto twist_topic = this->declare_parameter<std::string>(
        "vehicle_twist_topic", topic_or("/vehicle/twist", "/vehicle/twist"));
    const auto vcu_state_topic = this->declare_parameter<std::string>(
        "vcu_state_topic", topic_or("/vehicle/state_machine/state", "/vehicle/state_machine/state"));
    const auto bms_volt_topic = this->declare_parameter<std::string>(
        "bms_voltage_topic", topic_or("/vehicle/bms/voltage", "/vehicle/bms/voltage"));
    const auto bms_soc_topic = this->declare_parameter<std::string>(
        "bms_soc_topic", topic_or("/vehicle/bms/soc", "/vehicle/bms/soc"));

    const double wheelbase = this->get_parameter("wheelbase").as_double();
    const double max_steering_angle = this->get_parameter("max_steering_angle_rad").as_double();
    const double steering_sign = this->get_parameter("steering_sign").as_double();
    const double steering_gear_ratio = this->get_parameter("steering_gear_ratio").as_double();
    const bool direct_steering_mode = this->get_parameter("direct_steering_mode").as_bool();

    target_accel_mps2_.store(std::max(0.1, this->get_parameter("target_accel_mps2").as_double()));
    emergency_decel_mps2_.store(std::max(0.5, this->get_parameter("emergency_decel_mps2").as_double()));
    steering_rate_deg_s_.store(std::max(5.0, this->get_parameter("steering_rate_deg_s").as_double()));

    const std::string remote_ip = this->get_parameter("udp_remote_ip").as_string();
    const auto remote_port = this->get_parameter("udp_remote_port").as_int();
    if (remote_port < 1 || remote_port > 65535) {
        throw std::invalid_argument("udp_remote_port must be between 1 and 65535");
    }
    const auto imu_interval = this->get_parameter("imu_interval_ms").as_int();
    if (imu_interval < 10 || imu_interval >= 65535) {
        throw std::invalid_argument("imu_interval_ms must be between 10 and 65534");
    }
    imu_interval_ms_.store(static_cast<int>(imu_interval));

    const auto hb_interval_ms = std::max<int64_t>(100, this->get_parameter("heartbeat_interval_ms").as_int());
    require_autonomy_heartbeat_.store(this->get_parameter("require_autonomy_heartbeat").as_bool());
    autonomy_heartbeat_min_period_ms_.store(
        static_cast<int>(std::max<int64_t>(10, this->get_parameter("autonomy_heartbeat_min_period_ms").as_int())));
    vcu_heartbeat_timeout_ms_.store(
        static_cast<int>(std::max<int64_t>(250, this->get_parameter("vcu_heartbeat_timeout_ms").as_int())));
    vcu_drives_enables_.store(this->get_parameter("vcu_drives_enables").as_bool());
    command_brake_on_estop_.store(this->get_parameter("command_brake_on_estop").as_bool());
    override_autonomy_enable_.store(static_cast<int>(this->get_parameter("override_autonomy_enable").as_int()));
    override_motion_enable_.store(static_cast<int>(this->get_parameter("override_motion_enable").as_int()));

    const auto node_id = this->get_parameter("node_id").as_int();
    if (node_id != DEOS_NODE_ROS_BRIDGE) {
        throw std::invalid_argument("node_id must match the firmware ROS bridge route (4)");
    }
    imu_frame_id_ = this->get_parameter("imu_frame_id").as_string();
    base_frame_id_ = this->get_parameter("base_frame_id").as_string();

    // -----------------------------------------------------------------
    // 2. Instantiate OOP Domain Components
    // -----------------------------------------------------------------
    kinematics_ = std::make_unique<deos::AckermannKinematics>(
        wheelbase, max_steering_angle, steering_sign, steering_gear_ratio, direct_steering_mode);

    deos::SafetyConfig safety_cfg;
    safety_cfg.cmd_vel_timeout = std::chrono::milliseconds(this->get_parameter("cmd_vel_timeout_ms").as_int());
    safety_cfg.autonomy_timeout = std::chrono::milliseconds(this->get_parameter("autonomy_timeout_ms").as_int());
    safety_cfg.motion_timeout = std::chrono::milliseconds(this->get_parameter("motion_timeout_ms").as_int());
    safety_cfg.enable_timeouts = this->get_parameter("enable_safety_timeouts").as_bool();
    // When VCU drives enables, internal motion/autonomy flags are refreshed directly by VCU heartbeat/overrides
    safety_cfg.require_external_enables = true;
    safety_ = std::make_unique<deos::SafetySupervisor>(safety_cfg);

    codec_ = std::make_unique<deos::DeosCodec>(static_cast<uint8_t>(node_id));
    codec_->set_tx_observer([this](const deos_header_t& header, const uint8_t* payload,
                                   uint8_t length, bool success) {
        log_packet("TX", header, payload, length, success);
    });
    dispatcher_ = std::make_unique<deos::DeosMessageDispatcher>(static_cast<uint8_t>(node_id));

    param_callback_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;

            for (const auto& param : parameters) {
                const auto& name = param.get_name();
                if (name == "packet_log_mode") {
                    try {
                        (void)deos::parse_packet_log_mode(param.as_string());
                    } catch (const std::invalid_argument& error) {
                        result.successful = false;
                        result.reason = error.what();
                    }
                } else if (name == "wheelbase") {
                    const double val = param.as_double();
                    if (val > 0.1) {
                        kinematics_->set_wheelbase(val);
                    } else {
                        result.successful = false;
                        result.reason = "wheelbase must be > 0.1 m";
                    }
                } else if (name == "max_steering_angle_rad") {
                    const double val = param.as_double();
                    if (val > 0.05 && val < M_PI_2) {
                        kinematics_->set_max_steering_angle_rad(val);
                    } else {
                        result.successful = false;
                        result.reason = "max_steering_angle_rad must be between 0.05 and 1.57 rad";
                    }
                } else if (name == "steering_sign") {
                    kinematics_->set_steering_sign(param.as_double());
                } else if (name == "steering_gear_ratio") {
                    if (param.as_double() > 0.05) {
                        kinematics_->set_steering_gear_ratio(param.as_double());
                    } else {
                        result.successful = false;
                        result.reason = "steering_gear_ratio must be > 0.05";
                    }
                } else if (name == "direct_steering_mode") {
                    kinematics_->set_direct_steering_mode(param.as_bool());
                } else if (name == "target_accel_mps2") {
                    target_accel_mps2_.store(std::max(0.1, param.as_double()));
                } else if (name == "emergency_decel_mps2") {
                    emergency_decel_mps2_.store(std::max(0.5, param.as_double()));
                } else if (name == "steering_rate_deg_s") {
                    steering_rate_deg_s_.store(std::max(5.0, param.as_double()));
                } else if (name == "override_autonomy_enable") {
                    override_autonomy_enable_.store(static_cast<int>(param.as_int()));
                } else if (name == "override_motion_enable") {
                    override_motion_enable_.store(static_cast<int>(param.as_int()));
                } else if (name == "require_autonomy_heartbeat") {
                    require_autonomy_heartbeat_.store(param.as_bool());
                } else if (name == "autonomy_heartbeat_min_period_ms") {
                    if (param.as_int() >= 10) {
                        autonomy_heartbeat_min_period_ms_.store(static_cast<int>(param.as_int()));
                    } else {
                        result.successful = false;
                        result.reason = "autonomy_heartbeat_min_period_ms must be >= 10 ms";
                    }
                } else if (name == "cmd_vel_timeout_ms" || name == "autonomy_timeout_ms" ||
                           name == "motion_timeout_ms" || name == "enable_safety_timeouts") {
                    auto cfg = safety_->config();
                    if (name == "cmd_vel_timeout_ms") cfg.cmd_vel_timeout = std::chrono::milliseconds(param.as_int());
                    if (name == "autonomy_timeout_ms") cfg.autonomy_timeout = std::chrono::milliseconds(param.as_int());
                    if (name == "motion_timeout_ms") cfg.motion_timeout = std::chrono::milliseconds(param.as_int());
                    if (name == "enable_safety_timeouts") cfg.enable_timeouts = param.as_bool();
                    safety_->set_config(cfg);
                } else if (name == "imu_frame_id") {
                    imu_frame_id_ = param.as_string();
                } else if (name == "base_frame_id") {
                    base_frame_id_ = param.as_string();
                }
            }
            if (result.successful) {
                for (const auto& param : parameters) {
                    if (param.get_name() == "packet_log_mode") {
                        packet_log_mode_.store(deos::parse_packet_log_mode(param.as_string()));
                    }
                }
            }
            return result;
        });

    // -----------------------------------------------------------------
    // 3. Configure Transport
    // -----------------------------------------------------------------
    if (!transport_) {
        auto udp = std::make_shared<UdpTransport>();
        if (!udp->init(remote_ip, static_cast<uint16_t>(remote_port),
                       this->get_parameter("udp_interface").as_string())) {
            throw std::runtime_error("Failed to initialize STM32 UDP transport");
        }
        transport_ = udp;
    }

    // -----------------------------------------------------------------
    // 4. Configure CycloneDDS-Compatible QoS Profiles
    //    RELIABLE + VOLATILE matches both RELIABLE and BEST_EFFORT subscribers!
    // -----------------------------------------------------------------
    const auto reliable_qos = rclcpp::QoS(10).reliable().durability_volatile();
    const auto heartbeat_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    const auto imu_qos = rclcpp::QoS(20).reliable().durability_volatile();
    // BEST_EFFORT + KEEP_LAST(1) + VOLATILE: hem BEST_EFFORT hem RELIABLE heartbeat publisher'lariyla uyumludur
    const auto heartbeat_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    // -----------------------------------------------------------------
    // 5. Create Subscribers (ROS 2 -> Vehicle)
    // -----------------------------------------------------------------
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic, reliable_qos,
        std::bind(&DeosRosBridge::cmd_vel_callback, this, std::placeholders::_1));

    safety_estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        safety_estop_topic, reliable_qos,
        std::bind(&DeosRosBridge::safety_estop_callback, this, std::placeholders::_1));

    failsafe_estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        failsafe_estop_topic, reliable_qos,
        std::bind(&DeosRosBridge::failsafe_estop_callback, this, std::placeholders::_1));

    set_state_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
        set_state_topic, reliable_qos,
        std::bind(&DeosRosBridge::set_state_callback, this, std::placeholders::_1));

    autonomy_heartbeat_sub_ = this->create_subscription<std_msgs::msg::Empty>(
        vehicle_heartbeat_topic, heartbeat_qos,
        std::bind(&DeosRosBridge::autonomy_heartbeat_callback, this, std::placeholders::_1));

    signals_right_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        sig_right_topic, reliable_qos,
        std::bind(&DeosRosBridge::signals_right_callback, this, std::placeholders::_1));

    signals_left_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        sig_left_topic, reliable_qos,
        std::bind(&DeosRosBridge::signals_left_callback, this, std::placeholders::_1));

    signals_hazard_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        sig_hazard_topic, reliable_qos,
        std::bind(&DeosRosBridge::signals_hazard_callback, this, std::placeholders::_1));

    lights_brake_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        light_brake_topic, reliable_qos,
        std::bind(&DeosRosBridge::lights_brake_callback, this, std::placeholders::_1));

    lights_headlight_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        light_headlight_topic, reliable_qos,
        std::bind(&DeosRosBridge::lights_headlight_callback, this, std::placeholders::_1));

    // -----------------------------------------------------------------
    // 6. Create Publishers (Vehicle -> ROS 2)
    // -----------------------------------------------------------------
    if (vcu_drives_enables_.load()) {
        hw_motion_enable_pub_ = this->create_publisher<std_msgs::msg::Bool>(hw_motion_topic, reliable_qos);
        hw_autonomy_enable_pub_ = this->create_publisher<std_msgs::msg::Bool>(hw_autonomy_topic, reliable_qos);
    } else {
        autonomy_enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            hw_autonomy_topic, reliable_qos,
            std::bind(&DeosRosBridge::autonomy_enable_callback, this, std::placeholders::_1));
        motion_enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            hw_motion_topic, reliable_qos,
            std::bind(&DeosRosBridge::motion_enable_callback, this, std::placeholders::_1));
    }

    speed_pub_ = this->create_publisher<std_msgs::msg::Float32>(speed_topic, reliable_qos);
    steering_angle_pub_ = this->create_publisher<std_msgs::msg::Float32>(steering_topic, reliable_qos);
    vehicle_twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
        twist_topic, reliable_qos);
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic, imu_qos);
    system_state_pub_ = this->create_publisher<std_msgs::msg::UInt8>(vcu_state_topic, reliable_qos);
    bms_voltage_pub_ = this->create_publisher<std_msgs::msg::Float32>(bms_volt_topic, reliable_qos);
    bms_soc_pub_ = this->create_publisher<std_msgs::msg::Float32>(bms_soc_topic, reliable_qos);

    const std::string net_prefix = use_deos_ns ? root : "/deos";
    lighting_response_pub_ = this->create_publisher<std_msgs::msg::UInt8MultiArray>(
        net_prefix + "/lighting/response", reliable_qos);
    pong_pub_ = this->create_publisher<std_msgs::msg::UInt32>(net_prefix + "/network/pong", reliable_qos);
    ping_sub_ = this->create_subscription<std_msgs::msg::UInt32>(
        net_prefix + "/network/ping", reliable_qos,
        [this](const std_msgs::msg::UInt32& message) { send_ping(message.data); });

    // -----------------------------------------------------------------
    // 7. Register Message Handlers & Start Transport Worker
    // -----------------------------------------------------------------
    init_handlers();

    transport_->set_rx_callback([this](const uint8_t* data, size_t length) {
        this->handle_incoming_data(data, length);
    });

    send_imu_subscription();

    rx_thread_ = std::thread([this]() {
        while (running_.load(std::memory_order_acquire) && rclcpp::ok()) {
            transport_->poll(20);
        }
    });

    // -----------------------------------------------------------------
    // 8. Timers (50 ms Watchdog & Enable Publisher + Periodic VCU Heartbeat)
    // -----------------------------------------------------------------
    timeout_timer_ = this->create_wall_timer(
        50ms, std::bind(&DeosRosBridge::check_timeouts, this));

    heartbeat_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(hb_interval_ms),
        std::bind(&DeosRosBridge::heartbeat_tick, this));

    RCLCPP_INFO(
        this->get_logger(),
        "DEOS ROS 2 Bridge ready | deos_root='%s' | cmd_vel='%s' | imu='%s' | heartbeat='%s' (require=%s) | VCU->enables=%s | Node=0x%02X Proto=0x%02X",
        root.c_str(), cmd_vel_topic.c_str(), imu_topic.c_str(),
        vehicle_heartbeat_topic.c_str(),
        require_autonomy_heartbeat_.load() ? "true" : "false",
        vcu_drives_enables_.load() ? "true" : "false",
        codec_->source_node_id(), DEOS_PROTOCOL_VERSION);
}

void DeosRosBridge::send_imu_subscription()
{
    const auto interval = static_cast<uint16_t>(std::clamp(imu_interval_ms_.load(), 10, 65534));
    const auto subscription = deos::imu_subscription(interval);
    if (!codec_->send_frame(*transport_, subscription.header.priority,
                            subscription.header.message_class, subscription.header.service,
                            subscription.header.destination, subscription.header.command,
                            subscription.payload.data(), static_cast<uint8_t>(subscription.payload.size()))) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Failed to send IMU subscription request");
    }
}

void DeosRosBridge::send_stm32_heartbeat()
{
    deos_heartbeat_payload hb{};
    hb.current_state = kVcuStateActive;
    (void)codec_->send_frame(*transport_, DEOS_PRIO_NETWORK, DEOS_CLASS_NETWORK,
                             DEOS_SERVICE_SYSTEM, DEOS_NODE_MAIN_STM32,
                             DEOS_CMD_SYSTEM_HEARTBEAT, &hb, sizeof(hb));
}

void DeosRosBridge::autonomy_heartbeat_callback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    const auto now = std::chrono::steady_clock::now();
    const auto min_period_ms =
        static_cast<int64_t>(autonomy_heartbeat_min_period_ms_.load(std::memory_order_relaxed));
    {
        std::lock_guard<std::mutex> lock(hb_mutex_);
        if (last_forwarded_hb_time_.time_since_epoch().count() > 0) {
            const auto elapsed_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_forwarded_hb_time_).count();
            if (elapsed_ms < min_period_ms) {
                return;  // Maks frekans koruma limiti (yanlislikla yuksek Hz yayininda UDP tasmasi onlenir)
            }
        }
        last_forwarded_hb_time_ = now;
    }
    send_stm32_heartbeat();
}

void DeosRosBridge::heartbeat_tick()
{
    // 1. Otonom heartbeat zorunlu degilse (yalnizca masaustu tekil bridge testi),
    //    periyodik olarak STM32 heartbeat gonder. Normal suruste (require_autonomy_heartbeat=true)
    //    heartbeat YALNIZCA /deos/vehicle/heartbeat geldikce iletilir; boylece otonom stack
    //    kilitlenir/cokerse STM32 500 ms icinde FAULT durumuna gecer.
    if (!require_autonomy_heartbeat_.load(std::memory_order_acquire)) {
        send_stm32_heartbeat();
    }

    // 2. Re-send IMU subscription if STM32 booted late or reset (unless explicitly rejected by firmware)
    if (!imu_sub_acknowledged_.load(std::memory_order_acquire) &&
        !imu_sub_rejected_.load(std::memory_order_acquire)) {
        send_imu_subscription();
    } else if (imu_sub_acknowledged_.load(std::memory_order_acquire)) {
        const auto now = std::chrono::steady_clock::now();
        std::chrono::steady_clock::time_point last_rx;
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            last_rx = last_imu_rx_time_;
        }
        if (last_rx.time_since_epoch().count() > 0 && (now - last_rx) > 3s) {
            imu_sub_acknowledged_.store(false, std::memory_order_release);
            send_imu_subscription();
        }
    }
}

void DeosRosBridge::init_handlers()
{
    // 1. PING / PONG Handlers
    dispatcher_->register_handler(DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_PING,
        [this](const deos_header_t& header, const uint8_t* payload, uint8_t len) {
            if (header.message_class == DEOS_CLASS_NETWORK &&
                header.destination == codec_->source_node_id() &&
                len == sizeof(uint32_t)) {
                codec_->send_frame(*transport_, DEOS_PRIO_NETWORK, DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM,
                                   header.source, DEOS_CMD_SYSTEM_PONG,
                                   payload, sizeof(uint32_t));
            }
        });

    dispatcher_->register_handler(DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_PONG,
        [this](const deos_header_t& header, const uint8_t* payload, uint8_t len) {
            if (header.destination != codec_->source_node_id() ||
                header.source != DEOS_NODE_MAIN_STM32 || len != sizeof(uint32_t)) {
                return;
            }
            const auto id = deos_get_u32_le(payload);
            {
                std::lock_guard<std::mutex> lock(ping_mutex_);
                if (pending_ping_ != id || std::chrono::steady_clock::now() > ping_deadline_) {
                    return;
                }
                pending_ping_.reset();
            }
            std_msgs::msg::UInt32 pong;
            pong.data = id;
            pong_pub_->publish(pong);
        });

    const auto publish_lighting_response =
        [this](const deos_header_t& header, const uint8_t* payload, uint8_t len) {
            if (header.source != DEOS_NODE_MAIN_STM32 ||
                header.destination != codec_->source_node_id() || len == 0) {
                return;
            }
            const auto expected_length = payload[0] == DEOS_RESULT_SUCCESS
                ? 1 + sizeof(deos_lighting_status_payload) : 1;
            if (len != expected_length) {
                return;
            }
            std_msgs::msg::UInt8MultiArray response;
            response.data.push_back(header.command);
            response.data.insert(response.data.end(), payload, payload + len);
            lighting_response_pub_->publish(response);
        };
    for (const auto command : {DEOS_CMD_LIGHTING_TURN_ON, DEOS_CMD_LIGHTING_TURN_OFF}) {
        dispatcher_->register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_LIGHTING, command,
                                      publish_lighting_response);
    }

    dispatcher_->register_handler(DEOS_CLASS_RESPONSE, DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_SUBSCRIBE,
        [this](const deos_header_t& header, const uint8_t* payload, uint8_t len) {
            if (header.message_class != DEOS_CLASS_RESPONSE ||
                header.source != DEOS_NODE_IMU || header.destination != codec_->source_node_id() ||
                len == 0) {
                return;
            }
            if (payload[0] != 0) {
                imu_sub_rejected_.store(true, std::memory_order_release);
                RCLCPP_ERROR(this->get_logger(), "STM32 rejected IMU subscription (result %u)",
                             static_cast<unsigned>(payload[0]));
            } else {
                imu_sub_acknowledged_.store(true, std::memory_order_release);
                imu_sub_rejected_.store(false, std::memory_order_release);
                RCLCPP_INFO(this->get_logger(), "STM32 accepted IMU subscription");
            }
        });

    // 2. Heartbeat Telemetry Handler (Drives VCU state + motion_enable / autonomy_enable)
    dispatcher_->register_handler(DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_HEARTBEAT,
        [this](const deos_header_t&, const uint8_t* payload, uint8_t len) {
            if (len >= sizeof(deos_heartbeat_payload)) {
                const auto* hb = reinterpret_cast<const deos_heartbeat_payload*>(payload);
                bool state_changed = false;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    state_changed = (!has_vcu_heartbeat_ || vcu_state_ != hb->current_state);
                    vcu_state_ = hb->current_state;
                    last_vcu_heartbeat_time_ = std::chrono::steady_clock::now();
                    has_vcu_heartbeat_ = true;
                }
                // If VCU restarted from STANDBY/READY, clear IMU reject latch so subscription can retry
                if (state_changed && hb->current_state == kVcuStateReady) {
                    imu_sub_rejected_.store(false, std::memory_order_release);
                }

                auto state_msg = std::make_unique<std_msgs::msg::UInt8>();
                state_msg->data = hb->current_state;
                system_state_pub_->publish(std::move(state_msg));

                if (vcu_drives_enables_.load()) {
                    publish_vcu_enables();
                }
            }
        });

    // 3. IMU Telemetry Handler (Complementary Roll/Pitch + Continuous Gyro-Z Yaw Quaternion)
    dispatcher_->register_handler(DEOS_CLASS_STATUS, DEOS_SERVICE_SENSORS, DEOS_CMD_SENSOR_IMU_DATA,
        [this](const deos_header_t& header, const uint8_t* payload, uint8_t len) {
            if (header.message_class == DEOS_CLASS_STATUS &&
                header.source == DEOS_NODE_IMU && header.destination == codec_->source_node_id() &&
                len == sizeof(deos_sensor_imu_payload)) {
                const double ax = deos_get_i16_le(payload + offsetof(deos_sensor_imu_payload, accel_x)) * 0.01;
                const double ay = deos_get_i16_le(payload + offsetof(deos_sensor_imu_payload, accel_y)) * 0.01;
                const double az = deos_get_i16_le(payload + offsetof(deos_sensor_imu_payload, accel_z)) * 0.01;

                constexpr double DEG_TO_RAD = M_PI / 180.0;
                const double gx = (deos_get_i16_le(payload + offsetof(deos_sensor_imu_payload, gyro_x)) * 0.01) * DEG_TO_RAD;
                const double gy = (deos_get_i16_le(payload + offsetof(deos_sensor_imu_payload, gyro_y)) * 0.01) * DEG_TO_RAD;
                const double gz = (deos_get_i16_le(payload + offsetof(deos_sensor_imu_payload, gyro_z)) * 0.01) * DEG_TO_RAD;

                double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
                {
                    std::lock_guard<std::mutex> lock(imu_mutex_);
                    const auto now_steady = std::chrono::steady_clock::now();
                    last_imu_rx_time_ = now_steady;
                    imu_sub_acknowledged_.store(true, std::memory_order_release);

                    double dt = 0.0;
                    if (imu_time_initialized_) {
                        dt = std::chrono::duration<double>(now_steady - last_imu_sample_time_).count();
                        dt = std::clamp(dt, 0.0, 0.25);
                    } else {
                        imu_time_initialized_ = true;
                    }
                    last_imu_sample_time_ = now_steady;

                    // Integrate yaw around +Z (REP-103 ENU) and fuse roll/pitch with gravity vector
                    imu_yaw_rad_ = std::atan2(std::sin(imu_yaw_rad_ + gz * dt),
                                              std::cos(imu_yaw_rad_ + gz * dt));

                    const double acc_norm = std::sqrt(ax * ax + ay * ay + az * az);
                    if (acc_norm > 6.0 && acc_norm < 14.0) {
                        const double acc_roll = std::atan2(ay, az);
                        const double acc_pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));
                        constexpr double kAlpha = 0.96;
                        imu_roll_rad_ = kAlpha * (imu_roll_rad_ + gx * dt) + (1.0 - kAlpha) * acc_roll;
                        imu_pitch_rad_ = kAlpha * (imu_pitch_rad_ + gy * dt) + (1.0 - kAlpha) * acc_pitch;
                    } else {
                        imu_roll_rad_ += gx * dt;
                        imu_pitch_rad_ += gy * dt;
                    }

                    const double cr = std::cos(imu_roll_rad_ * 0.5);
                    const double sr = std::sin(imu_roll_rad_ * 0.5);
                    const double cp = std::cos(imu_pitch_rad_ * 0.5);
                    const double sp = std::sin(imu_pitch_rad_ * 0.5);
                    const double cy = std::cos(imu_yaw_rad_ * 0.5);
                    const double sy = std::sin(imu_yaw_rad_ * 0.5);

                    qw = cr * cp * cy + sr * sp * sy;
                    qx = sr * cp * cy - cr * sp * sy;
                    qy = cr * sp * cy + sr * cp * sy;
                    qz = cr * cp * sy - sr * sp * cy;
                }

                auto imu_msg = std::make_unique<sensor_msgs::msg::Imu>();
                imu_msg->header.stamp = this->now();
                imu_msg->header.frame_id = imu_frame_id_;

                imu_msg->orientation.w = qw;
                imu_msg->orientation.x = qx;
                imu_msg->orientation.y = qy;
                imu_msg->orientation.z = qz;
                imu_msg->orientation_covariance = {
                    0.02, 0.0,  0.0,
                    0.0,  0.02, 0.0,
                    0.0,  0.0,  0.05
                };

                imu_msg->linear_acceleration.x = ax;
                imu_msg->linear_acceleration.y = ay;
                imu_msg->linear_acceleration.z = az;
                imu_msg->linear_acceleration_covariance = {
                    0.04, 0.0,  0.0,
                    0.0,  0.04, 0.0,
                    0.0,  0.0,  0.04
                };

                imu_msg->angular_velocity.x = gx;
                imu_msg->angular_velocity.y = gy;
                imu_msg->angular_velocity.z = gz;
                imu_msg->angular_velocity_covariance = {
                    0.005, 0.0,   0.0,
                    0.0,   0.005, 0.0,
                    0.0,   0.0,   0.005
                };

                imu_pub_->publish(std::move(imu_msg));
            }
        });

    // 4. Traction Telemetry Handler (Publishes speed + TwistWithCovarianceStamped for EKF)
    dispatcher_->register_handler(DEOS_CLASS_STATUS, DEOS_SERVICE_TRACTION, DEOS_CMD_TRACTION_GET_STATUS,
        [this](const deos_header_t&, const uint8_t* payload, uint8_t len) {
            if (len == sizeof(deos_traction_status_payload)) {
                const auto* trac_st = reinterpret_cast<const deos_traction_status_payload*>(payload);
                float speed_ms = static_cast<float>(trac_st->current_speed) * 0.01f;
                if (trac_st->current_gear == DEOS_GEAR_REVERSE) {
                    speed_ms = -speed_ms;
                }
                latest_speed_mps_.store(speed_ms, std::memory_order_release);

                auto spd_msg = std::make_unique<std_msgs::msg::Float32>();
                spd_msg->data = speed_ms;
                speed_pub_->publish(std::move(spd_msg));

                publish_vehicle_twist();
            }
        });

    // 5. Steering Telemetry Handler (Converts actuator angle back to REP-103 front-wheel rad)
    dispatcher_->register_handler(DEOS_CLASS_STATUS, DEOS_SERVICE_STEERING, DEOS_CMD_STEERING_GET_STATUS,
        [this](const deos_header_t&, const uint8_t* payload, uint8_t len) {
            if (len == sizeof(deos_steering_status_payload)) {
                const auto* steer_st = reinterpret_cast<const deos_steering_status_payload*>(payload);
                const double raw_deg = static_cast<double>(steer_st->current_angle) * 0.01;
                const double scale = kinematics_->steering_sign() * kinematics_->steering_gear_ratio();
                const double wheel_deg = (std::abs(scale) > 1e-6) ? (raw_deg / scale) : raw_deg;
                const auto wheel_rad = static_cast<float>(wheel_deg * (M_PI / 180.0));
                latest_wheel_angle_rad_.store(wheel_rad, std::memory_order_release);

                auto ang_msg = std::make_unique<std_msgs::msg::Float32>();
                ang_msg->data = wheel_rad;
                steering_angle_pub_->publish(std::move(ang_msg));
            }
        });

    // 6. BMS Telemetry Handler
    dispatcher_->register_handler(DEOS_CLASS_STATUS, DEOS_SERVICE_BMS, DEOS_CMD_BMS_STATUS,
        [this](const deos_header_t&, const uint8_t* payload, uint8_t len) {
            if (len >= sizeof(deos_bms_status_payload)) {
                const auto* bms_st = reinterpret_cast<const deos_bms_status_payload*>(payload);
                auto volt_msg = std::make_unique<std_msgs::msg::Float32>();
                volt_msg->data = static_cast<float>(bms_st->pack_voltage) * 0.01f;
                bms_voltage_pub_->publish(std::move(volt_msg));

                auto soc_msg = std::make_unique<std_msgs::msg::Float32>();
                soc_msg->data = static_cast<float>(bms_st->state_of_charge) * 0.01f;
                bms_soc_pub_->publish(std::move(soc_msg));
            }
        });
}

void DeosRosBridge::publish_vehicle_twist()
{
    if (!vehicle_twist_pub_) {
        return;
    }
    const double v = static_cast<double>(latest_speed_mps_.load(std::memory_order_acquire));
    const double delta = static_cast<double>(latest_wheel_angle_rad_.load(std::memory_order_acquire));
    const double yaw_rate = kinematics_->compute_yaw_rate(v, delta);

    auto msg = std::make_unique<geometry_msgs::msg::TwistWithCovarianceStamped>();
    msg->header.stamp = this->now();
    msg->header.frame_id = base_frame_id_;
    msg->twist.twist.linear.x = v;
    msg->twist.twist.angular.z = yaw_rate;
    msg->twist.covariance.fill(0.0);
    msg->twist.covariance[0] = 0.02;   // vx variance (m/s)^2
    msg->twist.covariance[7] = 0.01;   // vy variance (non-holonomic ~0)
    msg->twist.covariance[35] = 0.04;  // vyaw variance (rad/s)^2
    vehicle_twist_pub_->publish(std::move(msg));
}

void DeosRosBridge::publish_vcu_enables()
{
    bool vcu_autonomy = false;
    bool vcu_motion = false;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const auto timeout = std::chrono::milliseconds(vcu_heartbeat_timeout_ms_.load());
        const bool hb_fresh =
            has_vcu_heartbeat_ && ((std::chrono::steady_clock::now() - last_vcu_heartbeat_time_) <= timeout);
        if (hb_fresh) {
            vcu_autonomy = (vcu_state_ == kVcuStateReady || vcu_state_ == kVcuStateActive);
            vcu_motion = (vcu_state_ == kVcuStateActive);
        }
    }

    const int ovr_auto = override_autonomy_enable_.load();
    const int ovr_mot = override_motion_enable_.load();
    if (ovr_auto >= 0) vcu_autonomy = (ovr_auto > 0);
    if (ovr_mot >= 0) vcu_motion = (ovr_mot > 0);

    safety_->set_autonomy_enabled(vcu_autonomy);
    safety_->set_motion_enabled(vcu_motion);

    if (hw_autonomy_enable_pub_) {
        auto auto_msg = std::make_unique<std_msgs::msg::Bool>();
        auto_msg->data = vcu_autonomy;
        hw_autonomy_enable_pub_->publish(std::move(auto_msg));
    }
    if (hw_motion_enable_pub_) {
        auto mot_msg = std::make_unique<std_msgs::msg::Bool>();
        mot_msg->data = vcu_motion;
        hw_motion_enable_pub_->publish(std::move(mot_msg));
    }
}

void DeosRosBridge::log_packet(const char* direction, const deos_header_t& header,
                               const uint8_t* payload, uint8_t length, bool success)
{
    if (!deos::should_log_packet(packet_log_mode_.load(), header)) return;
    const auto line = deos::format_packet_log(direction, header, payload, length, success);
    if (success) {
        RCLCPP_INFO(this->get_logger(), "%s", line.c_str());
    } else {
        RCLCPP_WARN(this->get_logger(), "%s", line.c_str());
    }
}

void DeosRosBridge::handle_incoming_data(const uint8_t* data, size_t length)
{
    deos_header_t header{};
    const uint8_t* payload = nullptr;
    uint8_t payload_len = 0;

    if (codec_->decode_frame(data, length, header, payload, payload_len)) {
        log_packet("RX", header, payload, payload_len);
        dispatcher_->dispatch(header, payload, payload_len);
    } else if (packet_log_mode_.load() != 0) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "PACKET RX INVALID bytes=%zu (not dispatched)", length);
    }
}

void DeosRosBridge::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Rejected non-finite Twist command");
        return;
    }

    if (!safety_->notify_cmd_vel()) {
        return;  // Motion inhibited by safety supervisor or E-Stop latch
    }

    const auto cmd = kinematics_->calculate(msg->linear.x, msg->angular.z);
    const auto now = std::chrono::steady_clock::now();

    // Release service brake when positive drive speed is commanded
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (brake_engaged_ && cmd.speed_mps > 0.02) {
            if (command_brake_on_estop_.load()) {
                uint8_t brake_release[4]{};
                deos_put_u16_le(brake_release, 0u);
                deos_put_u16_le(brake_release + 2, 0u);
                (void)codec_->send_frame(*transport_, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_COMMAND,
                                         kDeosServiceBrake, kDeosNodeBrake, kDeosCmdBrakeSetTarget,
                                         brake_release, sizeof(brake_release));
            }
            brake_engaged_ = false;
        }

        // 1. Send Gear Command only on transition or 1 Hz refresh (avoids 20-50 Hz CAN-FD flood)
        if (!last_sent_gear_.has_value() || *last_sent_gear_ != cmd.gear ||
            (now - last_gear_refresh_time_) >= 1s) {
            deos_traction_gear_payload gear_pl{};
            gear_pl.gear = cmd.gear;
            (void)codec_->send_frame(*transport_, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_COMMAND,
                                     DEOS_SERVICE_TRACTION, DEOS_NODE_TRACTION,
                                     DEOS_CMD_TRACTION_SET_GEAR, &gear_pl, sizeof(gear_pl));
            last_sent_gear_ = cmd.gear;
            last_gear_refresh_time_ = now;
        }
    }

    // 2. Send Traction Target Speed (0.01 m/s) with safe finite bounds clamping
    deos_traction_target_payload trac_pl{};
    const long raw_speed = std::lround(cmd.speed_mps * 100.0);
    const long raw_accel = std::lround(target_accel_mps2_.load() * 100.0);
    trac_pl.target_speed = static_cast<uint16_t>(std::clamp(raw_speed, 0L, 65535L));
    trac_pl.target_accel = static_cast<int16_t>(std::clamp(raw_accel, 10L, 32767L));
    (void)codec_->send_frame(*transport_, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_COMMAND,
                             DEOS_SERVICE_TRACTION, DEOS_NODE_TRACTION,
                             DEOS_CMD_TRACTION_SET_TARGET_SPEED, &trac_pl, sizeof(trac_pl));

    // 3. Send Steering Target Angle (0.01 deg) with safe int16 clamping
    deos_steering_target_payload steer_pl{};
    const long raw_angle = std::lround(cmd.steering_angle_deg * 100.0);
    const long raw_rate = std::lround(steering_rate_deg_s_.load() * 100.0);
    steer_pl.target_angle = static_cast<int16_t>(std::clamp(raw_angle, -32768L, 32767L));
    steer_pl.target_angular_velocity = static_cast<uint16_t>(std::clamp(raw_rate, 100L, 65535L));
    (void)codec_->send_frame(*transport_, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_COMMAND,
                             DEOS_SERVICE_STEERING, DEOS_NODE_STEERING,
                             DEOS_CMD_STEERING_SET_TARGET_ANGLE, &steer_pl, sizeof(steer_pl));
}

void DeosRosBridge::autonomy_enable_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    safety_->set_autonomy_enabled(msg->data);
}

void DeosRosBridge::motion_enable_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    safety_->set_motion_enabled(msg->data);
}

void DeosRosBridge::update_estop_latch()
{
    const bool estop = safety_estop_flag_.load(std::memory_order_acquire) ||
                       failsafe_estop_flag_.load(std::memory_order_acquire);
    const bool prev = safety_->is_external_estop();
    safety_->set_external_estop(estop);
    if (estop && !prev) {
        command_emergency_stop();
    }
}

void DeosRosBridge::safety_estop_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    safety_estop_flag_.store(msg->data, std::memory_order_release);
    update_estop_latch();
}

void DeosRosBridge::failsafe_estop_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    failsafe_estop_flag_.store(msg->data, std::memory_order_release);
    update_estop_latch();
}

void DeosRosBridge::set_state_callback(const std_msgs::msg::UInt8::SharedPtr msg)
{
    const uint8_t pl = msg->data;
    codec_->send_frame(*transport_, DEOS_PRIO_CONTROL, DEOS_CLASS_COMMAND, DEOS_SERVICE_SYSTEM,
                       DEOS_NODE_MAIN_STM32, DEOS_CMD_SYSTEM_SET_STATE,
                       &pl, sizeof(pl));
    RCLCPP_INFO(this->get_logger(), "Sent SET_STATE command: 0x%02X to Main STM32", msg->data);
}

void DeosRosBridge::heartbeat_callback(const std_msgs::msg::Empty::SharedPtr /*msg*/)
{
    deos_heartbeat_payload hb{};
    hb.current_state = static_cast<uint8_t>(DEOS_STATE_UNKNOWN);

    if (!codec_->send_frame(*transport_, DEOS_PRIO_NETWORK, DEOS_CLASS_NETWORK,
                            DEOS_SERVICE_SYSTEM, DEOS_NODE_MAIN_STM32,
                            DEOS_CMD_SYSTEM_HEARTBEAT, &hb, sizeof(hb))) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Failed to forward ROS 2 heartbeat to Main STM32");
    }
}

void DeosRosBridge::set_light_state(uint8_t light_id, bool enable, bool force_send)
{
    if (light_id < last_light_state_.size()) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!force_send && last_light_state_[light_id].has_value() &&
            *last_light_state_[light_id] == enable) {
            return;
        }
        last_light_state_[light_id] = enable;
    }

    const uint8_t cmd = enable ? DEOS_CMD_LIGHTING_TURN_ON : DEOS_CMD_LIGHTING_TURN_OFF;
    const uint8_t payload = light_id;

    codec_->send_frame(*transport_, DEOS_PRIO_CONTROL, DEOS_CLASS_COMMAND, DEOS_SERVICE_LIGHTING,
                       DEOS_NODE_MAIN_STM32, cmd,
                       &payload, sizeof(payload));
}

void DeosRosBridge::signals_right_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    set_light_state(DEOS_LIGHT_TURN_RIGHT, msg->data);
}

void DeosRosBridge::signals_left_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    set_light_state(DEOS_LIGHT_TURN_LEFT, msg->data);
}

void DeosRosBridge::signals_hazard_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    set_light_state(DEOS_LIGHT_TURN_LEFT, msg->data);
    set_light_state(DEOS_LIGHT_TURN_RIGHT, msg->data);
}

void DeosRosBridge::lights_brake_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    set_light_state(DEOS_LIGHT_BRAKE, msg->data);
}

void DeosRosBridge::lights_headlight_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    set_light_state(DEOS_LIGHT_HEADLIGHT, msg->data);
}

void DeosRosBridge::send_ping(uint32_t id)
{
    uint8_t payload[sizeof(id)];
    deos_put_u32_le(payload, id);
    std::lock_guard<std::mutex> lock(ping_mutex_);
    if (codec_->send_frame(*transport_, DEOS_PRIO_NETWORK, DEOS_CLASS_NETWORK, DEOS_SERVICE_SYSTEM,
                           DEOS_NODE_MAIN_STM32, DEOS_CMD_SYSTEM_PING, payload, sizeof(payload))) {
        pending_ping_ = id;
        ping_deadline_ = std::chrono::steady_clock::now() + 5s;
    } else {
        RCLCPP_WARN(this->get_logger(), "Failed to send PING to Main STM32");
    }
}

void DeosRosBridge::command_emergency_stop()
{
    const long decel_fixed = std::clamp(std::lround(emergency_decel_mps2_.load() * 100.0), 50L, 32767L);

    deos_traction_target_payload stop_pl{};
    stop_pl.target_speed = 0;
    stop_pl.target_accel = static_cast<int16_t>(decel_fixed);
    (void)codec_->send_frame(*transport_, DEOS_PRIO_CRITICAL_CONTROL, DEOS_CLASS_COMMAND,
                             DEOS_SERVICE_TRACTION, DEOS_NODE_TRACTION,
                             DEOS_CMD_TRACTION_SET_TARGET_SPEED, &stop_pl, sizeof(stop_pl));

    if (command_brake_on_estop_.load() && safety_->is_external_estop()) {
        uint8_t brake_pl[4]{};
        deos_put_u16_le(brake_pl, 10000u);  // 100.00 % brake demand on hard E-Stop
        deos_put_u16_le(brake_pl + 2, static_cast<uint16_t>(decel_fixed));
        (void)codec_->send_frame(*transport_, DEOS_PRIO_EMERGENCY, DEOS_CLASS_COMMAND,
                                 kDeosServiceBrake, kDeosNodeBrake, kDeosCmdBrakeSetTarget,
                                 brake_pl, sizeof(brake_pl));
        std::lock_guard<std::mutex> lock(state_mutex_);
        brake_engaged_ = true;
    }
}

void DeosRosBridge::check_timeouts()
{
    if (vcu_drives_enables_.load()) {
        publish_vcu_enables();
    }

    // Re-assert stop command periodically (every 200 ms = every 4th 50ms tick) while in hold/E-Stop
    // so a single dropped UDP packet can never leave the vehicle coasting!
    static thread_local uint32_t hold_tick_div = 0;
    const bool new_stop_event = safety_->evaluate_timeouts();
    if (new_stop_event) {
        hold_tick_div = 0;
        command_emergency_stop();
    } else if (safety_->should_hold_stop()) {
        if ((++hold_tick_div % 4u) == 0u) {
            command_emergency_stop();
        }
    } else {
        hold_tick_div = 0;
    }
}
