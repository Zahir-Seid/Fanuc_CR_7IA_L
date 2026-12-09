cmake_minimum_required(VERSION 3.16)
project(fanuc_cr7ia_l_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

# Used by MoveItConfigsBuilder to locate the URDF and SRDF.
install(
  FILES .setup_assistant
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
