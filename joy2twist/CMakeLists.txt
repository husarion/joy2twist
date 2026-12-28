cmake_minimum_required(VERSION 3.20)
project(joy2twist)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(GCC_COVERAGE_COMPILE_FLAGS
    "-pthread -DBOOST_ERROR_CODE_HEADER_ONLY -BOOST_SYSTEM_NO_DEPRECATED")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GCC_COVERAGE_COMPILE_FLAGS}")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(joy_linux REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(diagnostic_msgs REQUIRED)
include_directories(include)

add_executable(joy2twist src/main.cpp src/joy2twist_node.cpp src/joy_input.cpp)

target_link_libraries(
  joy2twist
  diagnostic_updater::diagnostic_updater
  geometry_msgs::geometry_msgs
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  std_msgs::std_msgs
  std_srvs::std_srvs)

add_executable(resilient_joy_linux_node src/resilient_joy_linux.cpp)
target_link_libraries(
  resilient_joy_linux_node diagnostic_msgs::diagnostic_msgs
  diagnostic_updater::diagnostic_updater rclcpp::rclcpp sensor_msgs::sensor_msgs)

install(TARGETS joy2twist resilient_joy_linux_node
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ros_testing REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test_gamepad_utils test/test_gamepad_utils.cpp)
  target_link_libraries(${PROJECT_NAME}_test_gamepad_utils
                        diagnostic_msgs::diagnostic_msgs)

  ament_add_gtest(${PROJECT_NAME}_test_shutdown_signal_watcher
                  test/test_shutdown_signal_watcher.cpp)

  ament_add_gtest(${PROJECT_NAME}_test_joy2twist_node test/test_joy2twist_node.cpp
                  src/joy2twist_node.cpp src/joy_input.cpp)
  target_link_libraries(
    ${PROJECT_NAME}_test_joy2twist_node
    diagnostic_updater::diagnostic_updater
    geometry_msgs::geometry_msgs
    rclcpp::rclcpp
    sensor_msgs::sensor_msgs
    std_msgs::std_msgs
    std_srvs::std_srvs)

  add_ros_test(test/resilient_joy_linux_shutdown.test.py TIMEOUT 60)
  add_ros_test(test/resilient_joy_linux_reconnect_shutdown.test.py TIMEOUT 60)
endif()

ament_export_include_directories(include)
ament_package()
