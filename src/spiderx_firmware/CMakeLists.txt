cmake_minimum_required(VERSION 3.8)
project(spiderx_firmware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# The safety core and the virtual servos: no ROS dependency.
add_library(spiderx_servo_bridge STATIC src/servo_bridge.cpp src/virtual_servo_bus.cpp)
target_include_directories(spiderx_servo_bridge PUBLIC include)
set_target_properties(spiderx_servo_bridge PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The ros2_control system plugin.
add_library(spiderx_servo_system SHARED src/servo_system.cpp)
target_link_libraries(spiderx_servo_system spiderx_servo_bridge)
ament_target_dependencies(spiderx_servo_system
  hardware_interface pluginlib rclcpp rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface spiderx_firmware_plugins.xml)

# Offline replay into virtual servos (used by scripts/servo_gait_report).
add_executable(servo_replay src/servo_replay.cpp)
target_link_libraries(servo_replay spiderx_servo_bridge)

install(TARGETS spiderx_servo_system LIBRARY DESTINATION lib)
install(TARGETS servo_replay RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/servo_gait_report DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY launch config urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_servo_bridge test/test_servo_bridge.cpp)
  target_link_libraries(test_servo_bridge spiderx_servo_bridge)
  if(TARGET gtest)  # the vendored gtest misses this header with GCC 13 and later
    target_compile_options(gtest PRIVATE "SHELL:-include cstdint")
  endif()
  ament_add_pytest_test(test_servo_bench test/test_servo_bench.py TIMEOUT 300)
  ament_add_pytest_test(test_servo_gait_replay test/test_servo_gait_replay.py TIMEOUT 300)
endif()

ament_package()
