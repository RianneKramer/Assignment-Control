cmake_minimum_required(VERSION 3.8)
project(phidget_control_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

find_path(PHIDGET22_INCLUDE_DIR NAMES phidget22.h)
find_library(PHIDGET22_LIBRARY NAMES phidget22)
if(NOT PHIDGET22_INCLUDE_DIR OR NOT PHIDGET22_LIBRARY)
  message(FATAL_ERROR "Phidget22 development files were not found.")
endif()

add_library(phidget_control_pkg SHARED
        src/stepper_channel.cpp
        src/phidget_position_hardware.cpp
        src/phidget_velocity_hardware.cpp
)

target_compile_features(phidget_control_pkg PUBLIC cxx_std_17)
target_include_directories(phidget_control_pkg PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PHIDGET22_INCLUDE_DIR}
)
target_link_libraries(phidget_control_pkg PUBLIC ${PHIDGET22_LIBRARY})
ament_target_dependencies(phidget_control_pkg PUBLIC
  hardware_interface pluginlib rclcpp rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(hardware_interface phidget_control_plugins.xml)

add_executable(open_channel_test src/open_channel_test.cpp)
target_link_libraries(open_channel_test phidget_control_pkg)
install(TARGETS open_channel_test DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS phidget_control_pkg
  EXPORT export_phidget_control_pkg
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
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

ament_export_targets(export_phidget_control_pkg HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)

ament_package()
