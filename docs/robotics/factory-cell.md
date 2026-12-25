# Factory cell (experiment)

Branch: `experiment/factory-cell` for the initial cell, with the inspection
display and real-model validation on `experiment/vision-validation` (branched
from `main`). The goal is a factory-style cell with a conveyor, camera-driven
inspection and an arm that sorts boards into accept / reject / review bins.

## Design decisions

- **Layout**: single CR-7iA/L sorter arm at world `(0.85, 1.0)` on its
  0.127 m mounting surface; an L-shaped infeed conveyor with an inspection
  camera over its stop point; a static staging table at the belt end; three
  coloured sorting bins on a static support table (top surface at world
  z = 0.597, flush under the bin floors). Work surfaces are raised to match
  the base-frame work plane (belt, staging and bin floors at world z = 0.627;
  robot `base_link` at world z = 0.127). The earlier two-arm layout
  (`dual_arm.launch.py`, `dual_moveit.launch.py`) is kept as a separate
  experiment.
- **Vision source**: Gazebo camera images for the default cell, or real held-out
  dataset photos via `inspection_source:=dataset` for the presentation
  display (see below). The synthetic `board_feeder` is only used by the
  standalone pipeline validation, not by the Gazebo cell.
- **Belt drive**: kinematic. The boards are plain dynamic bodies; the
  cell manager moves the active board along the centreline with Gazebo's
  `/world/factory/set_pose` service over gz-transport. The drive follows the
  arc length at 0.15 m/s, so the board stays on the centreline through the
  quarter-turn corner. `VelocityControl` was removed: its per-step velocity
  override fought the physical vacuum weld and ejected the board.
- **Vacuum attachment**: physical Gazebo `DetachableJoint` plugins on
  `link_6` (the fixed `vacuum_plate` is lumped into it by SDF conversion),
  one per board variant, plus the MoveIt planning-scene attachment for
  collision checks. Attach/detach is requested on
  `/vacuum/robot/<board>/attach|detach` and confirmed on
  `/model/<board>/detachable_joint/state`.
- **Board visibility**: `board_ok` starts on the belt; idle variants wait at
  `(6..8, 8, -5)`, below the floor and out of sight. After a decision the
  processed board stays displayed in the chosen bin; two boards sharing the
  reject bin are offset by ±0.04 m along y. The bin floors have collision
  geometry so the boards rest on them.

## Status

| Stage | State |
| --- | --- |
| 1. Factory world + conveyor + camera + arm | done (`factory.launch.py`) |
| 2. Camera-fed inspection | done: live frames, pad grid detection, verdicts and bins |
| 3. Single-arm sorter cell | done (`cell.launch.py`): kinematic belt drive, decision, physical pick/carry/place |
| 4. Three-variant validation | done: 3 consecutive cycles below |
| 5. Live inspection display + real vision model validation | done: Gazebo camera panel, YOLO held-out benchmark, cross-domain check ([`vision-validation.md`](vision-validation.md)) |
| 6. Real-dataset presentation display + bin stand table | done: one real test photo per inspection stop drives the normal sorting cycle; bins rest on a table |

Validated headless:

```bash
ros2 launch fanuc_cr7ia_l_bringup cell.launch.py headless:=true \
    cycles:=3 variants:=board_ok,board_missing_pad,board_bridge
```

Result: `board_ok -> accept`, `board_missing_pad -> reject (missing_pad)`,
`board_bridge -> reject (solder_bridge)`. Each board was welded to the
vacuum plate during transfer with its top ~2 mm below the plate face
(live FK telemetry measured a ~2.5 mm gap at lift-off closing to ~0 mm
during carry), then released and placed in its bin; final board centres
were `(1.10, 0.55, 0.631)` (accept) and `(1.10, 0.76 / 0.84, 0.631)`
(reject, two boards side by side). Cycles take ~32-36 s each at 8% joint
speed. The same three-cycle route was re-verified on
`experiment/vision-validation` with the inspection display and new launch
arguments.

## Inspection camera display

The Gazebo GUI shows the real rendered camera feed, not a texture on the PCB:
an `ImageDisplay` plugin named **Inspection Camera** is configured in
[`factory.sdf`](../../ros2_ws/src/fanuc_cr7ia_l_gazebo/world/factory.sdf) as a
640x520 floating panel anchored top-right of the 3D View, subscribed to
`/inspection/image_annotated`.

`cell.launch.py` (and standalone `factory.launch.py`) start
`inspection_viewer.py`, bridge gz `/camera/image` to ROS and ROS
`/inspection/image_annotated` back to gz, and keep the raw camera topic
available. The viewer overlays the verdict, confidence, target bin, defect
report and a defect-location marker, but only while a board is at the
inspection stop (`/cell/board_at_stop` from `cell_manager`); otherwise the
panel shows the belt grey, i.e. an empty belt with nothing to inspect. The
board is held at the stop for at least `inspection_hold` seconds (10 s
default) after arrival, so the annotated result stays readable before the
arm starts sorting; the verdict itself only appears `result_delay` seconds
(5 s default) after arrival, so the PCB photo is shown alone first, like a
real inspection. `inspection_view:=annotated` (default),
`inspection_view:=raw` and `inspection_view:=off` select the panel behaviour;
headless launches skip the viewer.

The three bin plates sit on a static grey support table (tabletop
`0.16 x 0.66 x 0.03 m` at `(1.10, 0.80, 0.582)` plus four legs) defined in
`factory.sdf` and added as a collision box to the MoveIt planning scene in
`cell_manager`. The table footprint matches the bin footprint so the arm's
initial homing sweep clears it; the bin placement heights are unchanged.

The default inspection backend stays OpenCV. YOLO models are selectable via
`inspection_backend:=yolo` with `inspection_model`, `inspection_thresholds`,
`inspection_imgsz`, `inspection_device` and
`inspection_python:=$PWD/Local/.venv/bin/python`; they are validated on real
PCB photographs but do not transfer to the flat rendered Gazebo boards (see
[`vision-validation.md`](vision-validation.md) and
[`pcb-sorting-pipeline.md`](pcb-sorting-pipeline.md)).

### Real dataset presentation mode

The same cell cycle can show real dataset photos in the inspection panel
instead of the rendered camera frames. `./start.sh [bare|solder]` (bash) or
`./start.zsh [bare|solder]` (zsh) wraps the launch below with the matching YOLO
model, thresholds and test split; or run it directly with
`inspection_source:=dataset` and `dataset_dir` pointing at a local image
folder (kept under gitignored `Local/`):

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch fanuc_cr7ia_l_bringup cell.launch.py \
  inspection_source:=dataset \
  dataset_dir:=$PWD/Local/vision-data/bare/dataset/final_bare/images/test \
  inspection_backend:=yolo \
  inspection_model:=$PWD/Local/vision-data/weights/pcb-bare-board-defect-detection-yolo26s.pt \
  inspection_thresholds:=$PWD/Local/vision-data/bare/thresholds.json \
  inspection_imgsz:=1024 inspection_device:=0 \
  inspection_python:=$PWD/Local/.venv/bin/python \
  decision_min_confidence:=0.0
```

The arm, belt and MoveIt run exactly as in the default cell. When a board
reaches the inspection stop, `dataset_feeder.py` publishes `pcb/board_id` and
exactly one image from the dataset directory on `/inspection/source/image`
(sorted order, or deterministic with `dataset_shuffle:=true`). The YOLO result
routes that board through `decision_node` as usual, and `cell_manager` carries
the simulated board to the staging table and places it in the decided bin.
The panel is belt grey while no board is at the stop, shows the real photo for
`result_delay` seconds (5 s default) before the verdict appears, then the photo
with all surviving YOLO boxes (verdict, confidence, target bin, board id) while
the board waits, and clears when the board leaves. The board stays at the stop
for `inspection_hold` seconds (10 s default, from arrival), or at least
`result_visible` seconds (4 s) after the decision when inference was slower
than the hold, so the verdict is readable before sorting. `decision_timeout`
(120 s) bounds the wait for the inspector. On a CPU-only machine run with
`inspection_device:=cpu` (and optionally a smaller `inspection_imgsz`); the
raw `/camera/image` chain is unchanged for `inspection_source:=sim` (the
default).

![Real dataset photo with YOLO boxes in the Gazebo inspection panel](../assets/vision/figures/gazebo_dataset_view.png)

### Recording a demo

Gazebo cannot export video (`gz sim --record` saves simulation state for
playback, not frames). Record the GUI with `ffmpeg`'s `x11grab` while the cell
runs:

```bash
# 6 minutes of the Gazebo window on display :1, scaled to 720p
ffmpeg -f x11grab -framerate 15 -video_size 1920x1080 -i :1 -t 360 \
  -vf scale=1280:720 -c:v libx264 -preset ultrafast -crf 28 \
  -pix_fmt yuv420p -movflags +faststart pipeline_demo.mp4
```

A shorter clip is fine too; `-t` controls the duration. The recorded demo is
[`docs/assets/vision/video/pipeline_demo.mp4`](../assets/vision/video/pipeline_demo.mp4).

The workspace can live under a path with spaces (external drives, WSL
mounts): the xacro commands and the `inspection_python` launch prefix are
quoted, since launch splits both with `shlex`.

## Findings

- Gazebo Harmonic has no metered conveyor belt system. Kinematic `set_pose`
  avoids both the `VelocityControl`/weld conflict and any path corner-cutting.
- gz-sim 8.15's `DetachableJoint` starts with `attachRequested = true`, so
  all three boards are welded to `link_6` as soon as the robot spawns. That
  drags the arm down and fails homing; `cell_manager` releases every
  startup weld and waits for the `detached` state before homing.
- The first publish on a fresh gz-transport topic can be dropped before
  discovery completes. `cell_manager` repeats attach/detach requests until
  the plugin state topic confirms the transition.
- PBR albedo textures on runtime-spawned models do not resolve (the board
  visual disappears); pads are modelled as gold cylinder geometry instead.
- Gazebo camera images are `rgb8`; convert to BGR before OpenCV.
- `vacuum_plate` is not a Gazebo link (fixed-joint lumping); use `link_6`.
- The vacuum plate face is flush with `tcp` (the 33 mm plate spans `tool0`
  to `tcp`), so there is no stand-off below it. The pick puts `tcp`
  `2 mm` above the board top, which makes the welded board sit visually
  against the suction face during carry. `SUCTION_OFFSET` is only the
  attached-board centre offset (`BOARD_SIZE / 2`) for the planning scene.
- `base_link` is spawned 127 mm above the floor. `cell_manager.arm_pose`
  maps world points to `base_link` by subtracting `(0.85, 1.0, 0.127)`. Ignoring the
  offset commanded every arm pose 127 mm too high in the world (the
  13 cm plate-to-board gap in the GUI). Raising the work surfaces by
  127 mm and subtracting it in `arm_pose` keeps the validated base-frame
  work heights unchanged and closes the physical gap.
- J5 tracking is the sensitive joint in Gazebo (position-only interface),
  and the position-only controller lags at speed. The cell runs at 8%
  joint speed in 0.8 rad chunks; this is stable after validating with the
  controller tolerances unchanged.
- Bins close to the arm base (`reject`, `review`) cannot reach the floor
  with the tool pointing down without `link_2` / `link_4` self-collision.
  Release clearance is per bin (`0.02` accept, `0.05` reject, `0.10`
  review) and `place_in_bin` then sets the board onto the bin floor.
- The belts/bins were padded with collision geometry to keep the grasps
  clear.
- The bin support table collision initially reached 4 cm closer to the arm
  base and blocked the startup homing sweep (`PATH_TOLERANCE_VIOLATED`).
  Shrinking the tabletop to the exact bin footprint (`0.16 x 0.66 m`) clears
  the sweep while still supporting all three bins.

## Cell layout

The belt is L-shaped: an infeed leg along +x, a round quarter-turn corner
(`CORNER = (0.2, 0.15)`, radius 0.15), and an outfeed leg along +y with the
inspection stop at y = 0.75. The staging table is at y = 1.13, and the bins
are centred at x = 1.10 with y = 0.55 / 0.80 / 1.05. Belt, staging and bin
floor tops are at world z = 0.627 (board centres at 0.631); the robot
`base_link` is at world z = 0.127. The camera gantry is raised with the
belt so the inspection framing is unchanged.

## Later work (TODO)

- **Vision-guided picking.** The arm should find the PCB from the camera,
  not assume it is exactly at the stop point. Planned steps:
  1. Board-pose detector node: segment the board, estimate `x, y, yaw`
     (minimum-area rectangle) and `z` from the belt plane, convert pixels
     to metres with the camera intrinsics, transform to `base_link`.
  2. Feed the detected pose into the pick (pre-grasp offset, descend,
     attach) instead of the hard-coded coordinates.
  3. Robustness rules: skip unreachable candidates, retry on a failed
     grasp, route ambiguous detections to review.
- Presentation study guide (separate task).

## Notes

- A stale `gz sim` process (the launcher is a `ruby` process, not `gz`)
  from a killed launch keeps serving the old world, and stale
  `cell_manager`/`inspection_node`/`decision_node` processes can keep
  commanding the same arm. Kill them before relaunching or changes
  silently do not apply.
- The rendered pad grid needs the camera on the board axis; a 5 cm offset
  cuts the fourth row from the frame.
- Work-plane height matters: at 0.23 m the wrist was nearly singular
  (`|sin q5| = 0.14`) and IK failed; the cell works with a 0.50 m
  base-frame work plane (world z = 0.627 on the 0.127 m mount).
- The earlier two-arm setup runs each arm's own `controller_manager` in a
  namespace via `ros_namespace`, with `ros2_controllers_dual.yaml`.
