#include "imu_control_pkg/ImuBroadcaster.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <exception>

#include "pluginlib/class_list_macros.hpp"

namespace imucontrol {

namespace {

constexpr auto sensor_name_parameter = "sensor_name";
constexpr auto frame_id_parameter = "frame_id";
constexpr auto odom_frame_id_parameter = "odom_frame_id";
constexpr auto calibration_samples_parameter = "calibration_samples";
constexpr auto settle_samples_parameter = "settle_samples";
constexpr auto default_odom_frame_id = "odom";
constexpr auto odom_topic_name = "~/odom";
constexpr int default_calibration_samples = 10;  // sensor must be at rest for this many samples
constexpr int default_settle_samples = 20;  // ignored before calibration, 10 s at 2 Hz
constexpr auto default_sensor_name = "imu_sensor";
constexpr auto default_frame_id = "imu_link";
constexpr auto topic_name = "~/imu";
constexpr double unknown_covariance = -1.0;  // marker defined by sensor_msgs/Imu

constexpr std::size_t angular_velocity_index = 0;
constexpr std::size_t linear_acceleration_index = 3;
constexpr std::size_t timestamp_index = 6;

// Must match the interfaces exported by the IMU hardware plugin.
constexpr std::array<const char *, 7> interface_names = {
    "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
    "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z",
    "timestamp"};

} // namespace

controller_interface::CallbackReturn ImuBroadcaster::on_init() {
    try {
        auto_declare<std::string>(sensor_name_parameter, default_sensor_name);
        auto_declare<std::string>(frame_id_parameter, default_frame_id);
        auto_declare<std::string>(odom_frame_id_parameter, default_odom_frame_id);
        auto_declare<int>(calibration_samples_parameter, default_calibration_samples);
        auto_declare<int>(settle_samples_parameter, default_settle_samples);
    } catch (const std::exception & error) {
        RCLCPP_ERROR(get_node()->get_logger(), "Cannot declare parameters: %s", error.what());
        return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration ImuBroadcaster::command_interface_configuration()
    const {
    return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration ImuBroadcaster::state_interface_configuration()
    const {
    controller_interface::InterfaceConfiguration configuration;
    configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto * interface_name : interface_names) {
        configuration.names.push_back(sensor_name_ + "/" + interface_name);
    }
    return configuration;
}

controller_interface::CallbackReturn ImuBroadcaster::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    sensor_name_ = get_node()->get_parameter(sensor_name_parameter).as_string();
    frame_id_ = get_node()->get_parameter(frame_id_parameter).as_string();

    odom_frame_id_ = get_node()->get_parameter(odom_frame_id_parameter).as_string();

    publisher_ = get_node()->create_publisher<sensor_msgs::msg::Imu>(
        topic_name, rclcpp::SystemDefaultsQoS());
    realtime_publisher_ =
        std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::Imu>>(publisher_);

    // No orientation (the MPU6050 gives raw values only) and no known covariances.
    auto & message = realtime_publisher_->msg_;
    message.header.frame_id = frame_id_;
    message.orientation_covariance[0] = unknown_covariance;
    message.angular_velocity_covariance[0] = unknown_covariance;
    message.linear_acceleration_covariance[0] = unknown_covariance;

    odom_publisher_ = get_node()->create_publisher<nav_msgs::msg::Odometry>(
        odom_topic_name, rclcpp::SystemDefaultsQoS());
    realtime_odom_publisher_ =
        std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
            odom_publisher_);
    realtime_odom_publisher_->msg_.header.frame_id = odom_frame_id_;
    realtime_odom_publisher_->msg_.child_frame_id = frame_id_;

    RCLCPP_INFO(get_node()->get_logger(), "Broadcasting sensor '%s' as frame '%s'",
                sensor_name_.c_str(), frame_id_.c_str());
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ImuBroadcaster::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    has_time_offset_ = false;
    last_esp32_time_s_ = -1.0;
    const auto samples = get_node()->get_parameter(calibration_samples_parameter).as_int();
    const auto settle = get_node()->get_parameter(settle_samples_parameter).as_int();
    odometry_.reset(static_cast<std::size_t>(samples < 0 ? 0 : samples),
                    static_cast<std::size_t>(settle < 0 ? 0 : settle));
    RCLCPP_INFO(get_node()->get_logger(),
                "Odometry: keep the sensor still and flat for %ld samples", samples + settle);
    return controller_interface::CallbackReturn::SUCCESS;
}

// ROS time = (ROS time at the first sample) + (ESP32 time - ESP32 time of the first sample).
rclcpp::Time ImuBroadcaster::to_ros_time(const rclcpp::Time & now, double esp32_time_s) {
    if (!has_time_offset_) {
        first_ros_time_ = now;
        first_esp32_time_s_ = esp32_time_s;
        has_time_offset_ = true;
    }
    return first_ros_time_ + rclcpp::Duration::from_seconds(esp32_time_s - first_esp32_time_s_);
}

// Integrates the new sample and publishes the pose and velocity (planar, yaw only).
void ImuBroadcaster::publish_odometry(const rclcpp::Time & stamp) {
    const bool was_calibrated = odometry_.is_calibrated();
    odometry_.update(state_interfaces_[linear_acceleration_index].get_value(),
                     state_interfaces_[linear_acceleration_index + 1].get_value(),
                     state_interfaces_[angular_velocity_index + 2].get_value(),
                     state_interfaces_[timestamp_index].get_value());
    if (!was_calibrated) {
        return;
    }
    const auto & state = odometry_.state();
    RCLCPP_DEBUG(get_node()->get_logger(), "Odometry x=%.4f y=%.4f yaw=%.4f vx=%.4f vy=%.4f",
                 state.x, state.y, state.yaw, state.vx, state.vy);
    if (realtime_odom_publisher_ && realtime_odom_publisher_->trylock()) {
        auto & message = realtime_odom_publisher_->msg_;
        message.header.stamp = stamp;
        message.pose.pose.position.x = state.x;
        message.pose.pose.position.y = state.y;
        message.pose.pose.orientation.z = std::sin(state.yaw / 2.0);
        message.pose.pose.orientation.w = std::cos(state.yaw / 2.0);
        message.twist.twist.linear.x = state.vx;
        message.twist.twist.linear.y = state.vy;
        message.twist.twist.angular.z = state.yaw_rate;
        realtime_odom_publisher_->unlockAndPublish();
    }
}

controller_interface::return_type ImuBroadcaster::update(
    const rclcpp::Time & time, const rclcpp::Duration & /*period*/) {
    const double esp32_time_s = state_interfaces_[timestamp_index].get_value();
    // The hardware plugin repeats the last sample while no new line arrives: publish only new ones.
    if (std::isnan(esp32_time_s) || esp32_time_s == last_esp32_time_s_) {
        return controller_interface::return_type::OK;
    }
    last_esp32_time_s_ = esp32_time_s;

    if (realtime_publisher_ && realtime_publisher_->trylock()) {
        auto & message = realtime_publisher_->msg_;
        message.header.stamp = to_ros_time(time, esp32_time_s);
        message.angular_velocity.x = state_interfaces_[angular_velocity_index].get_value();
        message.angular_velocity.y = state_interfaces_[angular_velocity_index + 1].get_value();
        message.angular_velocity.z = state_interfaces_[angular_velocity_index + 2].get_value();
        message.linear_acceleration.x = state_interfaces_[linear_acceleration_index].get_value();
        message.linear_acceleration.y =
            state_interfaces_[linear_acceleration_index + 1].get_value();
        message.linear_acceleration.z =
            state_interfaces_[linear_acceleration_index + 2].get_value();
        realtime_publisher_->unlockAndPublish();
        publish_odometry(message.header.stamp);
    }
    return controller_interface::return_type::OK;
}

} // namespace imucontrol

PLUGINLIB_EXPORT_CLASS(imucontrol::ImuBroadcaster, controller_interface::ControllerInterface)
