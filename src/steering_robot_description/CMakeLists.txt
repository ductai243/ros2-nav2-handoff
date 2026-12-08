cmake_minimum_required(VERSION 3.8)
project(steering_robot_description)

find_package(ament_cmake REQUIRED)

install(
  FILES
    bicycle_bot.urdf.xacro
    inertials.xacro
    lidar.xacro
    materials.xacro
    steer_bot.urdf.xacro
    wheel.xacro
  DESTINATION share/${PROJECT_NAME}/urdf
)

ament_package()
