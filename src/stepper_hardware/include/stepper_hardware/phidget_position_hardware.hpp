#ifndef STEPPER_HARDWARE__PHIDGET_POSITION_HARDWARE_HPP_
#define STEPPER_HARDWARE__PHIDGET_POSITION_HARDWARE_HPP_

#include <memory>
#include <vector>

#include "hardware_interface/hardware_component_interface.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "stepper_hardware/stepper_channel.hpp"

namespace stepper_hardware
{
class PhidgetPositionHardware : public hardware_interface::SystemInterface
{
public:
  PhidgetPositionHardware() = default;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  PhidgetParams params_;
  std::unique_ptr<StepperChannel> channel_;

  double pos_{0.0};
  double vel_{0.0};
  double cmd_pos_{0.0};
  double last_sent_{0.0};  // laatst naar de Phidget verstuurde doel
};
}  // namespace stepper_hardware

#endif  // STEPPER_HARDWARE__PHIDGET_POSITION_HARDWARE_HPP_