cmake_minimum_required(VERSION 3.8)
project(limo_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

# Stand-ins for the real robot's drivers: ros2 run limo_sim limo_base_sim.py / lidar_sim.py
install(PROGRAMS scripts/limo_base_sim.py scripts/lidar_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
