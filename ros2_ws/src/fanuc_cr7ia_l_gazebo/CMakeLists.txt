cmake_minimum_required(VERSION 3.16)
project(fanuc_cr7ia_l_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch world config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
