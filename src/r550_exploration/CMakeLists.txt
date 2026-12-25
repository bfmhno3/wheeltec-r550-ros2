cmake_minimum_required(VERSION 3.20)
project(r550_exploration CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME}_frontier src/frontier.cpp)
target_include_directories(
  ${PROJECT_NAME}_frontier
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(exploration_node src/exploration_node.cpp)
target_link_libraries(
  exploration_node
  ${PROJECT_NAME}_frontier
  ${geometry_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  tf2_ros::tf2_ros
)

install(TARGETS exploration_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frontier test/test_frontier.cpp)
  target_link_libraries(test_frontier ${PROJECT_NAME}_frontier)
endif()

ament_package()
