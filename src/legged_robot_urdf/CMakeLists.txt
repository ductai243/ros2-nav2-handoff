cmake_minimum_required(VERSION 3.8)
project(legged_robot_urdf)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch maps meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/teleop_gui.py
    scripts/row_waypoint_mission.py
    scripts/ackermann_cmd_filter.py
    scripts/livox_cloud_to_scan.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
