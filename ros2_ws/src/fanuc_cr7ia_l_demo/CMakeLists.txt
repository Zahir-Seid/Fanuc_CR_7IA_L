cmake_minimum_required(VERSION 3.8)
project(fanuc_cr7ia_l_demo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Importable library shared by the CLI demo and the sorting manager.
ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS scripts/pick_place_demo.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
