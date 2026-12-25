cmake_minimum_required(VERSION 3.20)
project(r550_simulation CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(r550_base REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
# Gazebo is not installed on the robot.
find_package(ros_gz_sim QUIET)

add_library(${PROJECT_NAME}_firmware src/firmware_model.cpp)
target_include_directories(
  ${PROJECT_NAME}_firmware
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(${PROJECT_NAME}_firmware r550_base::r550_base_protocol)

add_executable(emulator_node src/emulator_node.cpp)
target_link_libraries(
  emulator_node
  ${PROJECT_NAME}_firmware
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  util
)

install(TARGETS emulator_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch maps worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_gtest(test_firmware_model test/test_firmware_model.cpp)
  target_link_libraries(test_firmware_model ${PROJECT_NAME}_firmware)
  ament_add_ros_isolated_pytest_test(test_base_driver test/test_base_driver.py TIMEOUT 120)

  # Gazebo tests need a GPU or software EGL: `just sim-test` runs them, `just test` does not.
  if(ros_gz_sim_FOUND)
    foreach(
      name
      test_collision_monitor
      test_exploration
      test_follow_aruco
      test_follow_laser
      test_follow_line
      test_localization
      test_navigation
      test_simulation
    )
      ament_add_ros_isolated_pytest_test(${name} test/${name}.py TIMEOUT 300)
      set_property(TEST ${name} APPEND PROPERTY LABELS gazebo)
      set_property(TEST ${name} APPEND PROPERTY ENVIRONMENT GZ_PARTITION=r550_${name})
    endforeach()
  endif()
endif()

ament_package()
