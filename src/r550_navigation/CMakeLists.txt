cmake_minimum_required(VERSION 3.20)
project(r550_navigation CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_route_file src/route_file.cpp)
target_include_directories(
  ${PROJECT_NAME}_route_file
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(${PROJECT_NAME}_route_file PRIVATE yaml-cpp::yaml-cpp)

add_executable(route_node src/route_node.cpp)
target_link_libraries(
  route_node
  ${PROJECT_NAME}_route_file
  ${geometry_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${std_srvs_TARGETS}
  tf2_ros::tf2_ros
)

install(TARGETS route_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_gtest(test_route_file test/test_route_file.cpp)
  target_link_libraries(test_route_file ${PROJECT_NAME}_route_file)
  ament_add_ros_isolated_pytest_test(test_route_node test/test_route_node.py)
endif()

ament_package()
