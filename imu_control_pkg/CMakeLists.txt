cmake_minimum_required(VERSION 3.8)
project(imu_control_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)

# --- Create plugin library ---
add_library(imu_broadcaster SHARED
  src/ImuBroadcaster.cpp
  src/ImuOdometry.cpp
)
target_include_directories(imu_broadcaster PRIVATE include)
ament_target_dependencies(imu_broadcaster
  controller_interface
  nav_msgs
  pluginlib
  rclcpp
  realtime_tools
  sensor_msgs
)

# --- Export plugin ---
pluginlib_export_plugin_description_file(
  controller_interface
  imu_broadcaster_plugin.xml
)

# --- Install library and plugin blueprint ---
install(
  TARGETS imu_broadcaster
  LIBRARY DESTINATION lib
)

install(
  FILES imu_broadcaster_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
