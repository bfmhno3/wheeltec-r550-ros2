cmake_minimum_required(VERSION 3.20)
project(r550_bringup NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz udev DESTINATION share/${PROJECT_NAME})

ament_package()
