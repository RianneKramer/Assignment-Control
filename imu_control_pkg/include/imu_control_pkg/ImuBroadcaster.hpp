// Control plugin (broadcaster) for the IMU (Inertial Measurement Unit).
// Reads the state interfaces of the sensor "imu_sensor" provided by the IMU hardware plugin and
// publishes them as sensor_msgs/msg/Imu on ~/imu and the integrated pose as nav_msgs/msg/Odometry
// on ~/odom (see ImuOdometry). The header stamp comes from the ESP32 clock.
#pragma once

#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "imu_control_pkg/ImuOdometry.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace imucontrol {

class ImuBroadcaster : public controller_interface::ControllerInterface {
public:
    controller_interface::CallbackReturn on_init() override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    void publish_odometry(const rclcpp::Time & stamp);
    rclcpp::Time to_ros_time(const rclcpp::Time & now, double esp32_time_s);

    std::string sensor_name_;
    std::string frame_id_;
    std::string odom_frame_id_;

    ImuOdometry odometry_;
    std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::Odometry>> odom_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>
        realtime_odom_publisher_;

    std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::Imu>> publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::Imu>> realtime_publisher_;

    // ESP32 time of the first sample and the ROS time at that moment (see to_ros_time).
    bool has_time_offset_ = false;
    double first_esp32_time_s_ = 0.0;
    rclcpp::Time first_ros_time_;
    double last_esp32_time_s_ = -1.0;
};

} // namespace imucontrol
