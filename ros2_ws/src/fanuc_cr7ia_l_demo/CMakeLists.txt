cmake_minimum_required(VERSION 3.8)
project(fanuc_cr7ia_l_demo)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS scripts/pick_place_demo.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
