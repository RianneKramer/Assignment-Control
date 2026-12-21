// Hardware plugin for the IMU (Inertial Measurement Unit): an MPU6050 connected through an ESP32.
// Exposes the sensor data as ros2_control state interfaces of one sensor named "imu_sensor".
// The ESP32 sends text lines over USB serial, see ImuLineParser.
#pragma once

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include "hardware_interface/sensor_interface.hpp"
#include "imu_hardware_interface_pkg/ImuLineParser.hpp"
#include "imu_hardware_interface_pkg/SerialPort.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace imuhardware {

class ImuHardwareInterface : public hardware_interface::SensorInterface {
public:
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo & hardware_info) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::return_type read(
        const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    void store_sample(const ImuSample & sample);

    // Order matches the interface names in the source file:
    // angular_velocity x/y/z, linear_acceleration x/y/z, timestamp.
    std::array<double, 7> state_values_{};

    SerialPort serial_port_;
    ImuLineParser parser_;
    std::string serial_port_path_;
    int baud_rate_ = 0;
    std::size_t reported_dropped_lines_ = 0;
    std::chrono::steady_clock::time_point last_sample_time_;
};

} // namespace imuhardware
