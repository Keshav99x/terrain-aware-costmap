cmake_minimum_required(VERSION 3.8)
project(costmap_research_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  models
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/terrain_scan_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

