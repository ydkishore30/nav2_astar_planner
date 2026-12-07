cmake_minimum_required(VERSION 3.8)
project(nav2_astar_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)

# Nav2 global planner plugin (loaded by planner_server via pluginlib)
add_library(astar_global_planner SHARED src/astar_global_planner.cpp)
target_include_directories(astar_global_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(astar_global_planner
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav_msgs geometry_msgs tf2_ros pluginlib)
pluginlib_export_plugin_description_file(nav2_core astar_global_planner.xml)

install(TARGETS astar_global_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config maps DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_astar test/test_astar.cpp)
  target_include_directories(test_astar PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

  ament_add_gtest(test_map_utils test/test_map_utils.cpp)
  target_include_directories(test_map_utils PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

ament_export_include_directories(include)
ament_export_libraries(astar_global_planner)
ament_package()
