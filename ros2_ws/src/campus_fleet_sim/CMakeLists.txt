cmake_minimum_required(VERSION 3.8)
project(campus_fleet_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes config launch weights
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/fleet_charging_manager.py
    scripts/fleet_vision_monitor.py
    scripts/fleet_dashboard.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
