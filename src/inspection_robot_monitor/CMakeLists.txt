cmake_minimum_required(VERSION 3.8)
project(inspection_robot_monitor)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY rviz launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
