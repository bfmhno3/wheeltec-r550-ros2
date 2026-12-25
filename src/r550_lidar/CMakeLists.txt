cmake_minimum_required(VERSION 3.20)
project(r550_lidar CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(r550_serial REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(${PROJECT_NAME}_n10 src/n10.cpp)
target_include_directories(
  ${PROJECT_NAME}_n10
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

add_executable(n10_node src/n10_node.cpp)
target_link_libraries(
  n10_node
  ${PROJECT_NAME}_n10
  ${diagnostic_msgs_TARGETS}
  diagnostic_updater::diagnostic_updater
  r550_serial::r550_serial
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

install(TARGETS n10_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_gtest(test_n10 test/test_n10.cpp)
  target_link_libraries(test_n10 ${PROJECT_NAME}_n10)
  ament_add_ros_isolated_pytest_test(test_n10_node test/test_n10_node.py)
endif()

ament_package()
