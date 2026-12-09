# fanuc_cr7ia_l_pipeline

PCB inspection and sorting pipeline: synthetic board feeder, OpenCV
inspection, routing decision, and a sorting manager that moves boards with
the arm.

## Nodes

| Node | Role |
| --- | --- |
| `board_feeder.py` | Renders synthetic PCB images (deterministic per board id) on `pcb/board_id` + `pcb/board_image` |
| `inspection_node.py` | OpenCV pad/bridge inspection on `pcb/inspection_result` |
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
`InspectionResult` (verdict, confidence, defect type/location, report) and
`SortCommand` (board, bin, reason).

See [`docs/robotics/pcb-sorting-pipeline.md`](../../docs/robotics/pcb-sorting-pipeline.md)
for the data flow and decision rules.
