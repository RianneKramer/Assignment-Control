#include "stepper_hardware/phidget_position_hardware.hpp"

#include <cmath>
#include <exception>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace stepper_hardware
{
namespace
{
rclcpp::Logger logger() {return rclcpp::get_logger("PhidgetPositionHardware");}
}  // namespace

hardware_interface::CallbackReturn PhidgetPositionHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 1) {
    RCLCPP_ERROR(logger(), "Verwacht precies 1 joint, gevonden: %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // parameter uit de URDF
  auto get = [&](const std::string & key, double def) {
      const auto it = info_.hardware_parameters.find(key);
      return it == info_.hardware_parameters.end() ? def : std::stod(it->second);
    };

  // defaults in radialen (practicum: 1,8/16 graad per count, 180 gr/s^2, 90 gr/s)
  constexpr double kDegToRad = M_PI / 180.0;
  params_.hub_serial = static_cast<int>(get("hub_serial", 750313));
  params_.hub_port = static_cast<int>(get("hub_port", 0));
  params_.channel = static_cast<int>(get("channel", 0));
  params_.rescale = get("rescale", (1.8 / 16.0) * kDegToRad);
  params_.move_current = get("move_current", 0.35);
  params_.hold_current = get("hold_current", 0.10);
  params_.acceleration = get("acceleration", 180.0 * kDegToRad);
  params_.velocity_limit = get("velocity_limit", 90.0 * kDegToRad);
  params_.data_interval_ms = static_cast<int>(get("data_interval_ms", 20));
  params_.failsafe_ms = static_cast<int>(get("failsafe_ms", 1000));

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
PhidgetPositionHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> states;
  states.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &pos_);
  states.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &vel_);
  return states;
}

std::vector<hardware_interface::CommandInterface>
PhidgetPositionHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> commands;
  commands.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &cmd_pos_);
  return commands;
}

hardware_interface::CallbackReturn PhidgetPositionHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    channel_ = std::make_unique<StepperChannel>(params_);  // opent het kanaal
    channel_->configure(params_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Configureren mislukt: %s", e.what());
    channel_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetPositionHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  try {
    channel_->enableFailsafe(params_.failsafe_ms);
    pos_ = channel_->position();
    vel_ = channel_->velocity();
    cmd_pos_ = pos_; // begin op de huidige positie
    last_sent_ = pos_;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Activeren mislukt: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetPositionHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  if (channel_) {channel_->release();}  // Engaged uit, gooit geen exception
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetPositionHardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  channel_.reset();  // destructor sluit het kanaal
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetPositionHardware::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  channel_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PhidgetPositionHardware::on_error(
  const rclcpp_lifecycle::State &)
{
  channel_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type PhidgetPositionHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!channel_) {return hardware_interface::return_type::ERROR;}
  try {
    pos_ = channel_->position();
    vel_ = channel_->velocity();
    channel_->ensureHealthy();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "read(): %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PhidgetPositionHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!channel_) {return hardware_interface::return_type::ERROR;}
  try {
    channel_->resetFailsafe();
    // alleen sturen als het doel veranderd is, phidget plant zelf het profiel
    if (std::isfinite(cmd_pos_) && cmd_pos_ != last_sent_) {
      channel_->setTargetPosition(cmd_pos_);
      last_sent_ = cmd_pos_;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "write(): %s", e.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace stepper_hardware

PLUGINLIB_EXPORT_CLASS(
  stepper_hardware::PhidgetPositionHardware, hardware_interface::SystemInterface)