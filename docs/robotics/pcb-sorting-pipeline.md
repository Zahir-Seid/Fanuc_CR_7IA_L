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

# YOLO backend (needs the project venv with torch/ultralytics)
ros2 launch fanuc_cr7ia_l_pipeline pipeline.launch.py sim:=false dry_run:=true \
  inspection_backend:=yolo \
  inspection_model:=$PWD/Local/vision-data/weights/pcb-solder-defect-detection-yolo26m.pt \
  inspection_thresholds:=$PWD/Local/vision-data/solder/thresholds.json \
  inspection_imgsz:=800 inspection_device:=0 \
  inspection_python:=$PWD/Local/.venv/bin/python \
  decision_min_confidence:=0.0
```

Inspection launch arguments (on both `pipeline.launch.py` and
`cell.launch.py`): `inspection_backend` (`opencv`, `resnet` or `yolo`),
`inspection_model`, `inspection_thresholds`, `inspection_imgsz`,
`inspection_device`, `inspection_python` (interpreter prefix, e.g.
`$PWD/Local/.venv/bin/python`), and `decision_min_confidence`.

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
| `yolo` | YOLO26 detector (bare board or solder) | model-defined | `model_path`, ultralytics; optional `thresholds_path`, `imgsz`, `device`, `iou` |

The OpenCV backend is:

1. HSV threshold for gold pads.
2. Connected components: count pads and detect merged blobs (solder bridge).
3. Infer the 4x3 grid to locate a missing pad.
4. Confidence from the Laplacian variance (sharpness).

The `resnet` backend targets the
[pcb-defect-detection](https://github.com/fardinhossain007/pcb-defect-detection)
ResNet-18 model (DeepPCB fabrication defects); the `yolo` backend supports the
[pcb-solder-defect-detection-yolo26](https://github.com/ParsaVictor/pcb-solder-defect-detection-yolo26)
solder detector and the
[pcb-bare-board-defect-detection-yolo26](https://github.com/ParsaVictor/pcb-bare-board-defect-detection-yolo26)
bare-board detector. Both repos are the project's pretrained-model starting
points. `YoloBackend` loads the model-specific `imgsz` (1024 bare board, 800
solder), applies the published per-class `thresholds.json` (global fallback),
and returns `PASS` with confidence 1.0 when no filtered detection survives; a
node with a missing dependency or weights exits with a fatal message instead
of silently falling back. The ResNet checkpoint is not available locally, so
`resnet` remains unvalidated.

> **Domain caveat (measured):** the YOLO26 models were trained on real
> microscope/photo images of boards, while the Gazebo demo produces synthetic
> rendered images. On the held-out real test splits the deployed whole-image
> path reaches image-level recall 0.778 (bare board, FNR 0.222) and 0.919
> (solder, FNR 0.081); on 120 synthetic feeder boards and the three Gazebo
> camera frames both YOLO models miss the rendered defects, while OpenCV
> detects all of them. OpenCV therefore remains the default Gazebo backend;
> the YOLO models are validated for real-image streams and selectable per
> launch. Full tables and method: [`vision-validation.md`](vision-validation.md).

YOLO results also carry all surviving boxes (`detection_labels`,
`detection_confidences`, flattened normalized `detection_boxes`) so the viewer
can draw every detection, not only the top one.

Verdicts: `PASS` (0), `DEFECTIVE` (1), `REVIEW` (2). The Gazebo GUI shows the
live annotated camera view and verdict in a floating `ImageDisplay` panel.
For presentation, `cell.launch.py inspection_source:=dataset
dataset_dir:=...` shows one real dataset photo per inspection stop in the same
panel with YOLO; the board is still sorted by the arm
(see [`factory-cell.md`](factory-cell.md) and
[`vision-validation.md`](vision-validation.md)).

## Decision

| Inspection | Bin |
| --- | --- |
| `PASS` | `accept` |
| `DEFECTIVE` | `reject` |
| `REVIEW` | `review` |
| confidence < `0.6` (any verdict) | `review` |

With the YOLO backend, per-class detection thresholds already filter low
confidence boxes inside `inspection_node`; a surviving detection can still be
below `decision_node`'s default `0.6` (e.g. solder thresholds down to 0.214)
and is then routed to `review`. Use `decision_min_confidence:=0.0` to reject
every surviving YOLO detection, or keep `0.6` as an explicit safety floor.

## Sorting

`sorting_manager` queues `SortCommand`s and executes one board at a time with
the arm: the pick-and-place sequence from `fanuc_cr7ia_l_demo`, routed to the
selected bin. With `dry_run:=true` it only logs.
