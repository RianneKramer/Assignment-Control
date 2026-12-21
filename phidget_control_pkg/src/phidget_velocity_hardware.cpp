#include "phidget_control/phidget_velocity_hardware.hpp"

#include <cmath>
#include <exception>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace phidget_control
{
namespace
{
rclcpp::Logger logger() {return rclcpp::get_logger("PhidgetVelocityHardware");}
}  // namespace

hardware_interface::CallbackReturn PhidgetVelocityHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 1) {
    RCLCPP_ERROR(logger(), "Expected exactly one joint, found: %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    auto get = [&](const std::string & key, double def) {
        const auto it = info_.hardware_parameters.find(key);
        return it == info_.hardware_parameters.end() ? def : std::stod(it->second);
      };

    constexpr double kDegToRad = M_PI / 180.0;
    params_.hub_serial = static_cast<int>(get("hub_serial", 781050));
    params_.hub_port = static_cast<int>(get("hub_port", 0));
    params_.channel = static_cast<int>(get("channel", 0));
    params_.rescale = get("rescale", (1.8 / 16.0) * kDegToRad);
    params_.move_current = get("move_current", 0.35);
    params_.hold_current = get("hold_current", 0.10);
    params_.acceleration = get("acceleration", 180.0 * kDegToRad);
    params_.velocity_limit = get("velocity_limit", 90.0 * kDegToRad);
    params_.data_interval_ms = get("data_interval_ms", 20);
    params_.failsafe_ms = get("failsafe_ms", 1000);
    velocity_deadband_ = get("velocity_deadband", 0.03);

    if (
      !std::isfinite(params_.velocity_limit) || params_.velocity_limit <= 0.0 ||
      !std::isfinite(velocity_deadband_) || velocity_deadband_ < 0.0 ||
      velocity_deadband_ >= params_.velocity_limit)
    {
      RCLCPP_ERROR(
        logger(), "velocity_limit must be positive and velocity_deadband must be within its range");
      return hardware_interface::CallbackReturn::ERROR;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Invalid hardware parameter: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
PhidgetVelocityHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> states;
  states.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &pos_);
  states.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &vel_);
  return states;
}

std::vector<hardware_interface::CommandInterface>
PhidgetVelocityHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> commands;
  commands.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &cmd_vel_);
  return commands;
}

hardware_interface::CallbackReturn PhidgetVelocityHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    channel_ = std::make_unique<StepperChannel>(params_);
    channel_->configure(params_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Configuration failed: %s", e.what());
    channel_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetVelocityHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!channel_) {
    RCLCPP_ERROR(logger(), "Cannot activate: Phidget channel is not configured");
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    channel_->enableFailsafe(static_cast<int>(params_.failsafe_ms));
    channel_->setVelocityMode();
    pos_ = channel_->position();
    vel_ = channel_->velocity();
    cmd_vel_ = 0.0;
    last_sent_ = 0.0;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Activation failed: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetVelocityHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  if (channel_) {
    try {
      channel_->setVelocity(0.0);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger(), "Failed to stop Phidget on deactivation: %s", e.what());
      channel_->release();
      return hardware_interface::CallbackReturn::ERROR;
    }
    channel_->release();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetVelocityHardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  channel_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetVelocityHardware::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  channel_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetVelocityHardware::on_error(
  const rclcpp_lifecycle::State &)
{
  channel_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type PhidgetVelocityHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!channel_) {
    RCLCPP_ERROR(logger(), "Cannot read: Phidget channel is not configured");
    return hardware_interface::return_type::ERROR;
  }
  try {
    pos_ = channel_->position();
    vel_ = channel_->velocity();
    channel_->ensureHealthy();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "read() failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PhidgetVelocityHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!channel_) {
    RCLCPP_ERROR(logger(), "Cannot write: Phidget channel is not configured");
    return hardware_interface::return_type::ERROR;
  }
  if (!std::isfinite(cmd_vel_) || std::abs(cmd_vel_) > params_.velocity_limit) {
    RCLCPP_ERROR(
      logger(), "Velocity command %.6f exceeds the configured limit of +/- %.6f rad/s",
      cmd_vel_, params_.velocity_limit);
    return hardware_interface::return_type::ERROR;
  }

  try {
    channel_->resetFailsafe();
    const double velocity_command =
      std::abs(cmd_vel_) <= velocity_deadband_ ? 0.0 : cmd_vel_;
    if (velocity_command != last_sent_) {
      channel_->setVelocity(velocity_command);
      last_sent_ = velocity_command;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "write() failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace phidget_control

PLUGINLIB_EXPORT_CLASS(
  phidget_control::PhidgetVelocityHardware, hardware_interface::SystemInterface)
