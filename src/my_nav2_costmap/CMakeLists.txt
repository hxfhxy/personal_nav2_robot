cmake_minimum_required(VERSION 3.8)
project(my_nav2_costmap)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(temporal_voxel_grid STATIC
  src/temporal_voxel_grid.cpp
)
target_include_directories(temporal_voxel_grid PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(temporal_voxel_grid PUBLIC Eigen3::Eigen)
set_target_properties(temporal_voxel_grid PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(my_nav2_costmap SHARED
  src/temporal_voxel_layer.cpp
)
target_include_directories(my_nav2_costmap PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(my_nav2_costmap temporal_voxel_grid)
ament_target_dependencies(my_nav2_costmap
  rclcpp
  rclcpp_lifecycle
  nav2_costmap_2d
  nav2_util
  pluginlib
  sensor_msgs
  tf2_ros
  tf2_eigen
)

pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

install(TARGETS my_nav2_costmap
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
install(FILES costmap_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_temporal_voxel_grid test/test_temporal_voxel_grid.cpp)
  target_link_libraries(test_temporal_voxel_grid temporal_voxel_grid)
endif()

ament_export_include_directories(include)
ament_export_libraries(my_nav2_costmap)
ament_package()
