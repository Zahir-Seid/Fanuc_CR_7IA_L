cmake_minimum_required(VERSION 3.16)
project(fanuc_cr7ia_l_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch config rviz meshes
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
