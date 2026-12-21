#include "stepper_controllers/simple_position_controller.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <string>

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

using namespace std::chrono_literals;
using namespace std::placeholders;

namespace stepper_controllers
{

  //deconstructor
SimplePositionController::~SimplePositionController()
{
  stop_execution(); 
}

controller_interface::CallbackReturn SimplePositionController::on_init()
{ //voorbeeld van officiele documentatie gepakt
  try {
    param_listener_ = std::make_shared<simple_position_controller::ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SimplePositionController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL; //individueel want 1 joint
  config.names.push_back(params_.joint + "/" + hardware_interface::HW_IF_POSITION);
  return config;
}

controller_interface::InterfaceConfiguration
SimplePositionController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.push_back(params_.joint + "/" + hardware_interface::HW_IF_POSITION); // index [0] handig voor plotjuggler
  config.names.push_back(params_.joint + "/" + hardware_interface::HW_IF_VELOCITY); // index [1]
  return config;
}

controller_interface::CallbackReturn SimplePositionController::on_configure(
  const rclcpp_lifecycle::State &)
{
  param_listener_->refresh_dynamic_parameters(); //pakt meest recent geupdate parameters
  params_ = param_listener_->get_params();
  if (params_.joint.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter 'joint' is leeg");
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SimplePositionController::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (state_interfaces_.size() != 2 || command_interfaces_.size() != 1) {
    RCLCPP_ERROR(get_node()->get_logger(), "Onverwacht aantal interfaces geclaimd");
    return controller_interface::CallbackReturn::ERROR;
  }
  // Begin op de huidige positie zodat de arm bij activeren niet beweegt! (phidget practicum)

  //const double pos = state_interfaces_[0].get_value(); is deprecated

  const auto pos_opt = state_interfaces_[0].get_optional();
  if (!pos_opt.has_value()) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000, "Failed to read state interface");
    return controller_interface::CallbackReturn::ERROR; 
  }
  const double pos = pos_opt.value(); 

  pos_.store(pos);
  vel_.store(state_interfaces_[1].get_value());
  target_.store(pos);
  goal_active_.store(false);
  running_.store(true);

  //action server gedeelte van de plugin 
  action_server_ = rclcpp_action::create_server<Action>(
    get_node()->get_node_base_interface(), get_node()->get_node_clock_interface(),
    get_node()->get_node_logging_interface(), get_node()->get_node_waitables_interface(),
    std::string(get_node()->get_name()) + "/position",
    std::bind(&SimplePositionController::handle_goal, this, _1, _2),
    std::bind(&SimplePositionController::handle_cancel, this, _1),
    std::bind(&SimplePositionController::handle_accepted, this, _1));

  return controller_interface::CallbackReturn::SUCCESS;
}

//deactivatie
controller_interface::CallbackReturn SimplePositionController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  stop_execution();
  action_server_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

//bij error
controller_interface::CallbackReturn SimplePositionController::on_error(
  const rclcpp_lifecycle::State &)
{
  stop_execution();
  action_server_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

//als executie onderbroken wordt
void SimplePositionController::stop_execution()
{
  running_.store(false);  // execute() breekt een lopend goal dan af
  if (exec_thread_.joinable()) {
    exec_thread_.join();
  }
}

// update gebeurd real-time: alleen atomics
controller_interface::return_type SimplePositionController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  pos_.store(state_interfaces_[0].get_value()); //is eigenlijk deprecated maar werkt nog goed :)
  vel_.store(state_interfaces_[1].get_value());
  command_interfaces_[0].set_value(target_.load());
  return controller_interface::return_type::OK;
}

//handle goal van action server
rclcpp_action::GoalResponse SimplePositionController::handle_goal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal)
{
  if (!std::isfinite(goal->position)) {
    RCLCPP_WARN(get_node()->get_logger(), "Goal afgewezen: positie is geen geldig getal");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->max_velocity != 0.0 || goal->min_duration.sec != 0 ||
    goal->min_duration.nanosec != 0)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "min_duration en max_velocity worden genegeerd: Phidget plant het profiel zelf");
  }
  bool expected = false;
  if (!goal_active_.compare_exchange_strong(expected, true)) {
    RCLCPP_WARN(get_node()->get_logger(), "Goal afgewezen: er loopt al een goal");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

//bij het cancelen van de action
rclcpp_action::CancelResponse SimplePositionController::handle_cancel(
  std::shared_ptr<GoalHandle>)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

//als goal geaccepteerd word action server
void SimplePositionController::handle_accepted(std::shared_ptr<GoalHandle> goal_handle)
{
  if (exec_thread_.joinable()) {
    exec_thread_.join();  // het vorige goal is klaar (goal_active_ was false)
  }
  exec_thread_ = std::thread(&SimplePositionController::execute, this, goal_handle);
}

//goals daadwerkelijk uitvoeren
void SimplePositionController::execute(std::shared_ptr<GoalHandle> goal_handle)
{

  constexpr int kStableCycles = 3;  // aantal metingen achter elkaar zoals in wachtlus

  const double goal_pos = goal_handle->get_goal()->position;
  const double tol = params_.goal_tolerance;
  const double vel_tol = params_.stopped_velocity_tolerance;
  const auto timeout = std::chrono::duration<double>(params_.goal_timeout);
  const auto start = std::chrono::steady_clock::now();

  auto feedback = std::make_shared<Action::Feedback>();
  auto result = std::make_shared<Action::Result>();

  target_.store(goal_pos);
  int stable = 0;

  while (true) {
    const double pos = pos_.load();
    const double vel = vel_.load();

    if (!running_.load() || !rclcpp::ok()) {
      goal_handle->abort(result);
      break;
    }
    if (goal_handle->is_canceling()) {
      target_.store(pos);  // stop: houd de huidige positie aan
      goal_handle->canceled(result);
      break;
    }

    feedback->header.stamp = get_node()->now();
    feedback->header.frame_id = params_.joint;
    feedback->position = pos;
    feedback->velocity = vel;
    feedback->error = goal_pos - pos;
    goal_handle->publish_feedback(feedback);

    const bool done = std::abs(goal_pos - pos) <= tol && std::abs(vel) <= vel_tol;
    stable = done ? stable + 1 : 0;
    if (stable >= kStableCycles) {
      goal_handle->succeed(result);
      break;
    }
    if (std::chrono::steady_clock::now() - start > timeout) {
      RCLCPP_WARN(get_node()->get_logger(), "Goal afgebroken: timeout");
      target_.store(pos);
      goal_handle->abort(result);
      break;
    }
    std::this_thread::sleep_for(20ms);
  }
  goal_active_.store(false);
}

}  // namespace stepper_controllers

PLUGINLIB_EXPORT_CLASS(
  stepper_controllers::SimplePositionController, controller_interface::ControllerInterface)