#include "../include/stepper_hardware_pkg/dummy_hardware.hpp"
#include <cmath>
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace stepper_hardware
{
hardware_interface::CallbackReturn DummyHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.hardware_parameters.count("speed")) {
    speed_ = std::stod(info_.hardware_parameters.at("speed"));
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DummyHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> states;
  states.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &pos_);
  states.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &vel_);
  return states;
}

std::vector<hardware_interface::CommandInterface> DummyHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> commands;
  commands.emplace_back(info_.joints[0].name, hardware_interface::HW_IF_POSITION, &cmd_pos_);
  return commands;
}

hardware_interface::CallbackReturn DummyHardware::on_configure(const rclcpp_lifecycle::State &)
{
  pos_ = 0.0; vel_ = 0.0; cmd_pos_ = 0.0;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DummyHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DummyHardware::on_shutdown(const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DummyHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  vel_ = 0.0;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DummyHardware::on_error(const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DummyHardware::on_activate(const rclcpp_lifecycle::State &)
{
  cmd_pos_ = pos_;  // begin op de huidige positie, niet op 0
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DummyHardware::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
    //lineaire velocity-trajectory uit opdracht, let op is constant

    //verschil tussen target en huidige positie
  const double err = cmd_pos_ - pos_;

  // hoeveel sim motor in periode mag bewegen
  const double max_step = speed_ * period.seconds();
  if (std::abs(err) <= max_step) {
    //zet vel_ = 0, stap te klein
    pos_ = cmd_pos_;
    vel_ = 0.0;
  } else {
    //bewegen op constante snelheid
    vel_ = std::copysign(speed_, err); //copysign geeft de richting
    pos_ += vel_ * period.seconds();
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DummyHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;  // dummy: niets naar echte hardware
}
}  // namespace stepper_hardware

PLUGINLIB_EXPORT_CLASS(stepper_hardware::DummyHardware, hardware_interface::SystemInterface)