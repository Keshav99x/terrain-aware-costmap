cmake_minimum_required(VERSION 3.8)
project(test_zone_layer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/terrain_grid.cpp
  src/terrain_risk_layer.cpp
  src/test_zone_layer.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  nav_msgs
  nav2_costmap_2d
  nav2_util
  pluginlib
  rclcpp
)

add_executable(terrain_elevation_mapper
  src/terrain_elevation_mapper.cpp
)
target_link_libraries(terrain_elevation_mapper ${PROJECT_NAME})
ament_target_dependencies(terrain_elevation_mapper
  diagnostic_msgs
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
)

pluginlib_export_plugin_description_file(nav2_costmap_2d plugins.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS terrain_elevation_mapper
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_test_zone_layer
    test/test_zone_layer.cpp
  )
  target_link_libraries(test_test_zone_layer ${PROJECT_NAME})
  ament_target_dependencies(test_test_zone_layer
    nav2_costmap_2d
    pluginlib
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
)
ament_package()
