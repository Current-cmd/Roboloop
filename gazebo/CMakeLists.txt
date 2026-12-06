cmake_minimum_required(VERSION 3.16)
project(robot_digital_twin)

find_package(ament_cmake REQUIRED)

# Robot models (URDF/xacro), meshes and ROS 2 launch files.
# The ROS 1 launch/*.launch files are kept in the source tree for reference only.
install(DIRECTORY urdf meshes worlds scripts
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py" PATTERN "*.rviz")

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")
ament_package()
