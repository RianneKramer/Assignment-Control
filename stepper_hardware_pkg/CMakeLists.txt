cmake_minimum_required(VERSION 3.8)
project(stepper_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

find_path(PHIDGET22_INCLUDE_DIR NAMES phidget22.h)
find_library(PHIDGET22_LIBRARY NAMES phidget22)
if(NOT PHIDGET22_INCLUDE_DIR OR NOT PHIDGET22_LIBRARY)
  message(FATAL_ERROR "Phidget22 niet gevonden. Installeer de Phidget22 development files.")
endif()

add_library(stepper_hardware SHARED
        src/dummy_hardware.cpp
        ../src/stepper_hardware/src/stepper_channel.cpp
        ../src/stepper_hardware/src/phidget_position_hardware.cpp
)

add_executable(open_channel_test ../src/stepper_hardware/src/open_channel_test.cpp)
target_link_libraries(open_channel_test stepper_hardware)
install(TARGETS open_channel_test DESTINATION lib/${PROJECT_NAME})

target_compile_features(stepper_hardware PUBLIC cxx_std_17)
target_include_directories(stepper_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PHIDGET22_INCLUDE_DIR})

target_link_libraries(stepper_hardware PUBLIC ${PHIDGET22_LIBRARY})
ament_target_dependencies(stepper_hardware PUBLIC
  hardware_interface pluginlib rclcpp rclcpp_lifecycle)

pluginlib_export_plugin_description_file(hardware_interface stepper_hardware_plugins.xml)

install(DIRECTORY ../src/stepper_hardware/include DESTINATION ../src/stepper_hardware/include)
install(TARGETS stepper_hardware
  EXPORT export_stepper_hardware
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)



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

ament_export_targets(export_stepper_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)

ament_package()
