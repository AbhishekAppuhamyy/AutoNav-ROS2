cmake_minimum_required(VERSION 3.8)
project(maze_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch maps rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/custom_astar_navigator.py
  RENAME custom_astar_navigator
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
