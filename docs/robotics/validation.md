# Validation

Validation ensures the MATLAB and ROS 2 models describe the same robot and
that the ROS 2 model is structurally sound.

## Reference data (verified)

| Check | Value | Status |
| --- | --- | --- |
| Zero pose (`q = 0`), flange `tool0` | `[550, 0, 805] mm` | verified |
| Sample pose `q = [30, 20, -40, 10, 50, -15]°` | `[559.46, 335.29, 880.88] mm` | verified |
| Total mass | `55.4092 kg` | verified |
| DH model vs CAD URDF | `0.0036 mm` FK agreement | verified |
| MATLAB `importrobot` vs DH model | `3.5e-9 mm` FK, `9.0e-4 N·m` inverse dynamics | verified (per `GUIDE.md` §11.1) |

## 1. URDF structure

```bash
cd ros2_ws
colcon build --symlink-install && source install/setup.bash
SHARE=$(ros2 pkg prefix fanuc_cr7ia_l_description)/share/fanuc_cr7ia_l_description

check_urdf "$SHARE/urdf/cr7ial_cad.urdf"
xacro "$SHARE/urdf/fanuc_cr7ia_l.urdf.xacro" use_sim:=true > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
```

Pass criteria: single root `base_link`; six revolute joints; `tool0`, `tcp`,
`vacuum_plate` present; no parse errors.

## 2. Forward-kinematics acceptance test

The authoritative test is the sample pose from the report. Using the
`CR7Differential.m` / DH model as the reference:

| Case | Joint vector | Expected `tool0` position | Tolerance |
| --- | --- | --- | --- |
| Zero / L-pose | `0, 0, 0, 0, 0, 0` | `[550, 0, 805] mm` | 0.01 mm |
| Sample | `[30, 20, -40, 10, 50, -15]°` | `[559.46, 335.29, 880.88] mm` | 0.01 mm |

Expected orientation at the sample pose:

```text
R06 = [[ 0.3342  0.6526  0.6800]
       [ 0.3628 -0.7550  0.5462]
       [ 0.8699  0.0642 -0.4891]]
```

This can be checked with a small Python/KDL script, with `tf2_echo` after
setting the joints, or by MoveIt's FK service.

## 3. MATLAB ↔ URDF cross-check

```matlab
cd matlab
ok = CR7Differential.checkurdf('../urdf/cr7ial.urdf');
ok = CR7Differential.checkurdf('../ros2_ws/src/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf');
```

`checkurdf` compares forward kinematics, the mass matrix, the gravity vector and
inverse dynamics. It returns `false` when the Robotics System Toolbox is not
installed.

## 4. Motion planning

Plan a known trajectory in MoveIt 2 and verify:

- no self-collision or environment collision in RViz;
- joint limits respected (the limits above, not placeholders);
- end-effector reaches the target pose;
- `q5 = 0` is not used as a home state (wrist singularity).

Validated against the CAD model:

| Check | Result |
| --- | --- |
| `/compute_fk` at the sample pose | matches the DH model |
| IK for `home` (tcp `[600, 0, 420]` mm, tool down) | reachable, `|sin q5| = 0.84` |
| `/check_state_validity` for `home` / `ready` | valid, no contacts |
| `/plan_kinematic_path` `ready` → `home` | 8-point RRTConnect trajectory |

`ready` was originally a colliding pose (`link_2 <-> link_4`, 14 mm) and was
replaced with `q = [0, -0.2, 0.5, 0, 1.0, 0] rad`, which is collision-free.

## 5. Simulation

In Gazebo Harmonic, command a trajectory and confirm the joints track the
command, TF updates, and `gz_ros2_control` exposes the expected interfaces.

Validated headless:

```bash
ros2 launch fanuc_cr7ia_l_bringup sim.launch.py headless:=true use_rviz:=false
```

- `joint_state_broadcaster` and `joint_trajectory_controller` become `active`;
- `/joint_states` is published from the simulated robot;
- a MoveGroup goal executes to `home` with a maximum joint error of `0.71°`
  (tolerance `0.02 rad = 1.15°`).

### Pick-and-place

`fanuc_cr7ia_l_demo` builds a table, a PCB and three bins in the planning
scene, then grasps, transports and places the PCB:

| Check | Result |
| --- | --- |
| `pick_place_demo.py --bin accept` | complete, every move via Pilz PTP |
| `pick_place_demo.py --bin review` | complete, every move via Pilz PTP |
| Controller errors during both runs | none |

The grasp is a planning-scene attachment (virtual suction); it is not a
Gazebo physics constraint.

### PCB sorting pipeline

The synthetic feeder encodes one case per board id; the inspection only sees
the image.

| Board | Ground truth | Inspection | Routed to |
| --- | --- | --- | --- |
| PCB-0001 | PASS | PASS, conf 1.00 | accept |
| PCB-0002 | PASS | PASS, conf 1.00 | accept |
| PCB-0003 | blurred | REVIEW, conf 0.02 | review |
| PCB-0004 | missing pad | DEFECTIVE, 11/12 pads | reject |
| PCB-0005 | solder bridge | DEFECTIVE, merged blob | reject |
| PCB-0006 | PASS | PASS, conf 1.00 | accept |

- Logic-only run (`sim:=false dry_run:=true`): all six routings correct.
- Full run in Gazebo: **12 boards sorted** (two cycles) by the arm, routing
  matching the ground truth, with no controller errors.

## 6. Vision models and inspection display

Full method, per-class tables, provenance and figures:
[`vision-validation.md`](vision-validation.md).

| Check | Result |
| --- | --- |
| YOLO26s bare-board detector on held-out real test split (1017 images) | mAP@50 0.9264, mAP@50-95 0.6115; image recall 0.7780, FNR 0.2220, precision 0.9635, FPR 0.1471 |
| YOLO26m solder detector on held-out real test split (686 images) | mAP@50 0.8828, mAP@50-95 0.6381; image recall 0.9189, FNR 0.0811, precision 0.9958, FPR 0.0023 |
| ResNet-18 bare-board classifier | unvalidated (checkpoint unavailable) |
| Cross-domain check (120 synthetic boards + 3 Gazebo camera frames) | OpenCV exact on synthetic, detects both defective Gazebo frames; both YOLO models miss rendered defects and pass blurred/synthetic boards |
| Three-cycle headless cell regression | `board_ok -> accept`, `board_missing_pad -> reject`, `board_bridge -> reject` |
| Gazebo GUI inspection panel | live camera image + verdict overlay verified (`PASS`, conf 1.00, bin accept); dataset mode shows the real PCB photo with YOLO box, verdict, confidence, bin and board id while a board is at the stop, and the belt-grey idle panel otherwise (`gazebo_dataset_view.png`) |
| Bin support table + OpenCV cell regression | three headless cycles after adding the table: `board_ok -> accept`, `board_missing_pad -> reject`, `board_bridge -> reject` |
| Dataset-mode cell run | two headless cycles with the YOLO backend: `01_clean -> accept`, `02_short -> reject`, both sorted by the arm; one dataset image per inspection stop |
| Inspection result hold | board stays at the stop until 10 s have elapsed since arrival (YOLO decision at ~3.5 s, so ~6.5 s extra hold); result remains on the panel in the meantime |
| Verdict display delay | GUI-confirmed: panel shows the PCB photo with `INSPECTING ...` for the first 5 s after arrival, then the verdict until the board leaves (`result_delay`, `RESULT_DELAY` in the start scripts) |
| CPU inference | YOLO26s on CPU after warm-up: 0.17 s at `imgsz=640`, 0.42 s at `imgsz=1024`; one headless cycle with `inspection_device:=cpu inspection_imgsz:=640` routed `01_clean -> accept` and was sorted by the arm |
| Pipeline demo video | 6-minute screen recording of the dataset-mode cell (`docs/assets/vision/video/pipeline_demo.mp4`) |
| YOLO backend ROS smoke test under `Local/.venv` | model loaded on GPU (`device=0`), results published and consumed by `decision_node`; missing dependency/weights fail fast |

OpenCV remains the default Gazebo inspection backend; YOLO is selectable and
validated for real-image inputs.

## 7. Regression table

Add a row for every acceptance case; keep expected values derived from the DH
model, never from the URDF under test.
