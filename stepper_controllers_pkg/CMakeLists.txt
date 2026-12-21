cmake_minimum_required(VERSION 3.8)
project(stepper_controllers_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)

# gegenereerde parameter-bibliotheek (maakt een eigen target aan)
generate_parameter_library(simple_position_controller_parameters
        src/simple_position_controller_parameters.yaml)

add_library(stepper_controllers_pkg SHARED
        src/simple_position_controller.cpp
)

target_compile_features(stepper_controllers_pkg PUBLIC cxx_std_17)
target_include_directories(stepper_controllers_pkg PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(stepper_controllers_pkg PUBLIC
  hardware_interface controller_interface pluginlib rclcpp rclcpp_lifecycle control_msgs rclcpp_action)
target_link_libraries(stepper_controllers_pkg PUBLIC simple_position_controller_parameters)

pluginlib_export_plugin_description_file(controller_interface stepper_controllers_pkg_plugins.xml)

install(DIRECTORY include DESTINATION include)
install(TARGETS stepper_controllers_pkg simple_position_controller_parameters
  EXPORT export_stepper_controllers_pkg
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(export_stepper_controllers_pkg HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface controller_interface pluginlib rclcpp rclcpp_lifecycle control_msgs rclcpp_action)

ament_package()