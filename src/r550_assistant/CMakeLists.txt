cmake_minimum_required(VERSION 3.20)
project(r550_assistant CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(CURL REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME}_chat_client src/chat_client.cpp)
target_include_directories(
  ${PROJECT_NAME}_chat_client
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
  ${PROJECT_NAME}_chat_client
  PUBLIC nlohmann_json::nlohmann_json
  PRIVATE CURL::libcurl
)

add_library(${PROJECT_NAME}_tools src/tools.cpp)
target_include_directories(
  ${PROJECT_NAME}_tools
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
  ${PROJECT_NAME}_tools
  PUBLIC nlohmann_json::nlohmann_json
  PRIVATE yaml-cpp::yaml-cpp
)

add_executable(assistant_node src/assistant_node.cpp)
target_link_libraries(
  assistant_node
  ${PROJECT_NAME}_chat_client
  ${PROJECT_NAME}_tools
  CURL::libcurl
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

install(TARGETS assistant_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_assistant test/test_assistant.py)
endif()

ament_package()
