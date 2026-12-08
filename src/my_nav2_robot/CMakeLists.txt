cmake_minimum_required(VERSION 3.10)
project(my_nav2_robot)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/ground_truth_tf.py
  scripts/dynamic_obstacles.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  urdf
  maps
  config
  rviz
  behavior_trees
  scripts
  DESTINATION share/${PROJECT_NAME}
)

install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../config/launch.json"
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
