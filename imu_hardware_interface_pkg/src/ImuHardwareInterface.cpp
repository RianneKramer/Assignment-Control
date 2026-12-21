#include "imu_hardware_interface_pkg/ImuHardwareInterface.hpp"

#include <chrono>
#include <cstddef>
#include <exception>
#include <limits>

#include "pluginlib/class_list_macros.hpp"

namespace imuhardware {

namespace {

constexpr auto sensor_name = "imu_sensor";
constexpr auto serial_port_parameter = "serial_port";
constexpr auto baud_rate_parameter = "baud_rate";
constexpr auto default_serial_port = "/dev/ttyUSB0";
constexpr int default_baud_rate = 115200;
constexpr int warning_period_ms = 2000;
// The ESP32 sends every 500 ms, so 2 s without a sample means 4 missed ones.
constexpr double stale_timeout_s = 2.0;

constexpr std::size_t angular_velocity_index = 0;
constexpr std::size_t linear_acceleration_index = 3;
constexpr std::size_t timestamp_index = 6;

constexpr std::array<const char *, 7> interface_names = {
    "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
    "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z",
    "timestamp"};

} // namespace

hardware_interface::CallbackReturn ImuHardwareInterface::on_init(
    const hardware_interface::HardwareInfo & hardware_info) {
    if (hardware_interface::SensorInterface::on_init(hardware_info) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (info_.sensors.size() != 1 || info_.sensors[0].name != sensor_name) {
        RCLCPP_ERROR(get_logger(), "Expected exactly one <sensor> named '%s' in the URDF",
                     sensor_name);
        return hardware_interface::CallbackReturn::ERROR;
    }

    const auto & parameters = info_.hardware_parameters;
    const auto port_it = parameters.find(serial_port_parameter);
    serial_port_path_ = port_it != parameters.end() ? port_it->second : default_serial_port;

    const auto baud_it = parameters.find(baud_rate_parameter);
    try {
        baud_rate_ = baud_it != parameters.end() ? std::stoi(baud_it->second) : default_baud_rate;
    } catch (const std::exception &) {
        RCLCPP_ERROR(get_logger(), "Parameter '%s' is not a number: '%s'", baud_rate_parameter,
                     baud_it->second.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_logger(), "IMU on %s at %d baud", serial_port_path_.c_str(), baud_rate_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ImuHardwareInterface::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (std::size_t index = 0; index < interface_names.size(); ++index) {
        state_interfaces.emplace_back(sensor_name, interface_names[index], &state_values_[index]);
    }
    return state_interfaces;
}

hardware_interface::CallbackReturn ImuHardwareInterface::on_configure(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    if (!serial_port_.open(serial_port_path_, baud_rate_)) {
        RCLCPP_ERROR(get_logger(), "Cannot open the IMU serial port: %s",
                     serial_port_.error_message().c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_logger(), "Serial port %s opened", serial_port_path_.c_str());
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ImuHardwareInterface::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    // Start from a clean state so the first sample is fresh.
    serial_port_.flush_input();
    parser_ = ImuLineParser();
    reported_dropped_lines_ = 0;
    // NaN = no sample yet, so the broadcaster does not take the initial zeros as a measurement.
    state_values_[timestamp_index] = std::numeric_limits<double>::quiet_NaN();
    last_sample_time_ = std::chrono::steady_clock::now();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ImuHardwareInterface::on_cleanup(
    const rclcpp_lifecycle::State & /*previous_state*/) {
    serial_port_.close();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ImuHardwareInterface::read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
    std::string bytes;
    if (!serial_port_.read_available(bytes)) {
        RCLCPP_ERROR(get_logger(), "IMU serial port lost: %s",
                     serial_port_.error_message().c_str());
        return hardware_interface::return_type::ERROR;
    }
    parser_.append(bytes);

    if (parser_.dropped_lines() != reported_dropped_lines_) {
        reported_dropped_lines_ = parser_.dropped_lines();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), warning_period_ms,
                             "Dropped %zu invalid IMU lines so far", reported_dropped_lines_);
    }

    const auto now = std::chrono::steady_clock::now();
    if (const auto sample = parser_.take_latest_sample()) {
        store_sample(*sample);
        last_sample_time_ = now;
    } else if (std::chrono::duration<double>(now - last_sample_time_).count() > stale_timeout_s) {
        // Keep the last good values.
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), warning_period_ms,
                             "No IMU sample for more than %.1f s, keeping the last values",
                             stale_timeout_s);
    }
    return hardware_interface::return_type::OK;
}

void ImuHardwareInterface::store_sample(const ImuSample & sample) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
        state_values_[angular_velocity_index + axis] = sample.angular_velocity[axis];
        state_values_[linear_acceleration_index + axis] = sample.linear_acceleration[axis];
    }
    state_values_[timestamp_index] = sample.timestamp_s;
}

} // namespace imuhardware

PLUGINLIB_EXPORT_CLASS(imuhardware::ImuHardwareInterface, hardware_interface::SensorInterface)
