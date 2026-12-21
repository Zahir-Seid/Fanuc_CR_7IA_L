cmake_minimum_required(VERSION 3.8)
project(fanuc_cr7ia_l_pipeline)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/board_feeder.py
    scripts/cell_manager.py
    scripts/dataset_feeder.py
    scripts/inspection_node.py
    scripts/inspection_viewer.py
    scripts/decision_node.py
    scripts/sorting_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
