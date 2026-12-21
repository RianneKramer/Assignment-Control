#ifndef PHIDGET_CONTROL__PHIDGET_VELOCITY_HARDWARE_HPP_
#define PHIDGET_CONTROL__PHIDGET_VELOCITY_HARDWARE_HPP_

#include <memory>
#include <vector>

#include "hardware_interface/hardware_component_interface.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "phidget_control/stepper_channel.hpp"

namespace phidget_control
{
class PhidgetVelocityHardware : public hardware_interface::SystemInterface
{
public:
  PhidgetVelocityHardware() = default;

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
  double cmd_vel_{0.0};
  double last_sent_{0.0};
  double velocity_deadband_{0.03};
};
}  // namespace phidget_control

#endif  // PHIDGET_CONTROL__PHIDGET_VELOCITY_HARDWARE_HPP_
