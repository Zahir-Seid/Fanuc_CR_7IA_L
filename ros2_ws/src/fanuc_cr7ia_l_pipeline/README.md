# fanuc_cr7ia_l_pipeline

PCB inspection and sorting pipeline: synthetic board feeder, OpenCV
inspection, routing decision, and a sorting manager that moves boards with
the arm.

## Nodes

| Node | Role |
| --- | --- |
| `board_feeder.py` | Renders synthetic PCB images (deterministic per board id) on `pcb/board_id` + `pcb/board_image` |
| `dataset_feeder.py` | Publishes one real PCB image per inspection stop from a local directory (presentation mode) |
| `inspection_node.py` | OpenCV, ResNet or YOLO inspection on `pcb/inspection_result` |
| `inspection_viewer.py` | Draws the camera/dataset image with verdict and boxes for the Gazebo panel |
| `cell_manager.py` | Drives the factory cell cycle and publishes `cell/board_at_stop` |
| `decision_node.py` | Routes the board to `accept` / `reject` / `review` on `pcb/sort_command` |
| `sorting_manager.py` | Queues commands and runs the pick-and-place for each bin |

## Usage

```bash
cd ros2_ws && source install/setup.bash

# Full pipeline in Gazebo
ros2 launch fanuc_cr7ia_l_pipeline pipeline.launch.py

# Logic only (no simulation)
ros2 launch fanuc_cr7ia_l_pipeline pipeline.launch.py sim:=false dry_run:=true period:=4.0
```

## Interfaces

Messages live in `fanuc_cr7ia_l_interfaces`:
`InspectionResult` (verdict, confidence, defect type/location, report and,
for YOLO, all surviving detection labels/confidences/normalized boxes) and
`SortCommand` (board, bin, reason).

See [`docs/robotics/pcb-sorting-pipeline.md`](../../../docs/robotics/pcb-sorting-pipeline.md)
for the data flow and decision rules.
