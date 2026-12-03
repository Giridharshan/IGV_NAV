cmake_minimum_required(VERSION 3.16)
project(rocker_bogie_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/odom_to_path.py scripts/eval_odom.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
