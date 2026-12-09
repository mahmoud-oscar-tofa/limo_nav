cmake_minimum_required(VERSION 3.8)
project(limo_nav2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/live_map.py scripts/bump_guard.py scripts/live_map_core.py
  scripts/depth_obstacles.py scripts/depth_obstacles_core.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
