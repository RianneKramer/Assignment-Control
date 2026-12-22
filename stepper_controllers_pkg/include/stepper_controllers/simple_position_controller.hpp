#ifndef STEPPER_CONTROLLERS_PKG_SIMPLE_POSITION_CONTROLLER_HPP_
#define STEPPER_CONTROLLERS_PKG_SIMPLE_POSITION_CONTROLLER_HPP_

#include <atomic>
#include <memory>
#include <thread>
#include <vector>

#include "control_msgs/action/single_joint_position.hpp"
#include "controller_interface/controller_interface.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "simple_position_controller_parameters.hpp"

namespace stepper_controllers
{
class SimplePositionController : public controller_interface::ControllerInterface
{
public:
  using Action = control_msgs::action::SingleJointPosition;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  SimplePositionController() = default;
  ~SimplePositionController() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Action::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(std::shared_ptr<GoalHandle> goal_handle);
  void handle_accepted(std::shared_ptr<GoalHandle> goal_handle);
  void execute(std::shared_ptr<GoalHandle> goal_handle);
  void stop_execution();

  std::shared_ptr<simple_position_controller::ParamListener> param_listener_;
  simple_position_controller::Params params_;

  rclcpp_action::Server<Action>::SharedPtr action_server_;
  std::thread exec_thread_;

  // Gedeeld tussen update() (real-time) en de action-thread.
  std::atomic<double> target_{0.0};
  std::atomic<double> pos_{0.0};
  std::atomic<double> vel_{0.0};
  std::atomic<bool> running_{false};      // controller is actief
  std::atomic<bool> goal_active_{false};  // er loopt een goal
};
}  // namespace stepper_controllers

#endif  // STEPPER_CONTROLLERS_PKG_SIMPLE_POSITION_CONTROLLER_HPP_