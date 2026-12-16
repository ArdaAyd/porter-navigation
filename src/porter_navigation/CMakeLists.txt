cmake_minimum_required(VERSION 3.20)
project(porter_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config maps rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/wasd_teleop.py scripts/delivery_mission.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
