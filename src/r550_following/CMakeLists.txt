cmake_minimum_required(VERSION 3.20)
project(r550_following CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS calib3d core imgproc tracking)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME}_laser_target src/laser_target.cpp)
target_include_directories(
  ${PROJECT_NAME}_laser_target
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(laser_target_node src/laser_target_node.cpp)
target_link_libraries(
  laser_target_node
  ${PROJECT_NAME}_laser_target
  ${geometry_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

add_library(${PROJECT_NAME}_box_bearing src/box_bearing.cpp)
target_include_directories(
  ${PROJECT_NAME}_box_bearing
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(${PROJECT_NAME}_box_bearing opencv_calib3d opencv_core)

add_executable(visual_target_node src/visual_target_node.cpp)
target_link_libraries(
  visual_target_node
  ${PROJECT_NAME}_box_bearing
  cv_bridge::cv_bridge
  ${geometry_msgs_TARGETS}
  opencv_imgproc
  opencv_tracking
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  tf2_ros::tf2_ros
)

install(TARGETS laser_target_node visual_target_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_laser_target test/test_laser_target.cpp)
  target_link_libraries(test_laser_target ${PROJECT_NAME}_laser_target)
  ament_add_gtest(test_box_bearing test/test_box_bearing.cpp)
  target_link_libraries(test_box_bearing ${PROJECT_NAME}_box_bearing)
endif()

ament_package()
