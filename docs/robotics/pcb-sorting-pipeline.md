# PCB sorting pipeline

The pipeline turns a stream of PCB boards into robot sorting actions:

```text
board_feeder ──► inspection_node ──► decision_node ──► sorting_manager ──► MoveIt 2 / Gazebo
   (id+image)      (InspectionResult)      (SortCommand)      (pick & place)
```

All stages are separate ROS 2 nodes; every arrow is a topic with a typed
message from
[`fanuc_cr7ia_l_interfaces`](../../ros2_ws/src/fanuc_cr7ia_l_interfaces).

| Stage | Node | Publishes |
| --- | --- | --- |
| Feeder | `board_feeder.py` | `pcb/board_id` (`std_msgs/String`), `pcb/board_image` (`sensor_msgs/Image`) |
| Inspection | `inspection_node.py` | `pcb/inspection_result` (`InspectionResult`) |
| Decision | `decision_node.py` | `pcb/sort_command` (`SortCommand`) |
| Sorting | `sorting_manager.py` | drives the arm through `fanuc_cr7ia_l_demo` |

## Running

```bash
cd ros2_ws && source install/setup.bash

# Full pipeline in Gazebo
ros2 launch fanuc_cr7ia_l_pipeline pipeline.launch.py

# Headless
ros2 launch fanuc_cr7ia_l_pipeline pipeline.launch.py headless:=true use_rviz:=false

# Logic only, no simulation (dry run logs the routing)
ros2 launch fanuc_cr7ia_l_pipeline pipeline.launch.py sim:=false dry_run:=true period:=4.0
```

## Inspection

`board_feeder` renders a synthetic PCB image (green board, traces, a 4x3 pad
grid) that encodes a defect determined by the board id, so a board always
looks the same. Possible cases: clean board, missing pad, solder bridge, and
an out-of-focus image. The ground truth is logged by the feeder only.

`inspection_node` selects a backend with the `backend` parameter:

| Backend | Model | Classes | Needs |
| --- | --- | --- | --- |
| `opencv` (default) | Classical OpenCV | pads, bridges | - |
| `resnet` | ResNet-18 (bare PCB) | ok, open, short, mousebite, spur, copper, pin-hole | `model_path`, torch/torchvision |
| `yolo` | YOLO (solder defects) | model-defined | `model_path`, ultralytics |

The OpenCV backend is:

1. HSV threshold for gold pads.
2. Connected components: count pads and detect merged blobs (solder bridge).
3. Infer the 4x3 grid to locate a missing pad.
4. Confidence from the Laplacian variance (sharpness).

The `resnet` backend targets the
[pcb-defect-detection](https://github.com/fardinhossain007/pcb-defect-detection)
ResNet-18 model (DeepPCB fabrication defects); the `yolo` backend targets the
[pcb-solder-defect-detection-yolo26](https://github.com/ParsaVictor/pcb-solder-defect-detection-yolo26)
detector for populated boards. Both repos are the project's pretrained-model
starting points. A node with a missing dependency or weights exits with a
fatal message instead of silently falling back.

> **Domain caveat:** these models were trained on real microscope/photo images
> of boards, while the Gazebo demo produces synthetic rendered images. Expect
> to fine-tune before trusting them on simulation frames.

Verdicts: `PASS` (0), `DEFECTIVE` (1), `REVIEW` (2).

## Decision

| Inspection | Bin |
| --- | --- |
| `PASS` | `accept` |
| `DEFECTIVE` | `reject` |
| `REVIEW` | `review` |
| confidence < `0.6` (any verdict) | `review` |

## Sorting

`sorting_manager` queues `SortCommand`s and executes one board at a time with
the arm: the pick-and-place sequence from `fanuc_cr7ia_l_demo`, routed to the
selected bin. With `dry_run:=true` it only logs.
