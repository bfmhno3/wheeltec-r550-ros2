cmake_minimum_required(VERSION 3.20)
project(r550_description NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch meshes rviz urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_description test/test_description.py)
endif()

ament_package()
