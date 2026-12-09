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

## 5. Simulation

In Gazebo Harmonic, command a trajectory and confirm the joints track the
command, TF updates, and `gz_ros2_control` exposes the expected interfaces.

## 6. Regression table

Add a row for every acceptance case; keep expected values derived from the DH
model, never from the URDF under test.
