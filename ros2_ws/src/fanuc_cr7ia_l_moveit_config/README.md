# fanuc_cr7ia_l_moveit_config

MoveIt 2 configuration for the FANUC CR-7iA/L, built against the CAD-derived
description.

## Contents

| Path | Purpose |
| --- | --- |
| `config/fanuc_cr7ia_l.srdf` | Planning group `arm`, end effector, collision pairs, `home`/`ready` states |
| `config/joint_limits.yaml` | Datasheet velocity limit `8.72665 rad/s`; acceleration assumption `20 rad/s²` |
| `config/kinematics.yaml` | KDL IK solver |
| `config/moveit_controllers.yaml` | `joint_trajectory_controller` execution |
| `config/ompl_planning.yaml` | OMPL pipeline (MoveIt 2.12 `planning_plugins` format) |
| `config/pilz_cartesian_limits.yaml` | Pilz Cartesian limits |
| `rviz/moveit.rviz` | RViz layout with the MotionPlanning panel |
| `.setup_assistant` | Locates the URDF/SRDF for `MoveItConfigsBuilder` |
| `launch/move_group.launch.py` | Launch `move_group` only |
| `launch/demo.launch.py` | RViz + MoveIt demo |

## Usage

```bash
cd ros2_ws && source install/setup.bash
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py

# Headless validation
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py use_rviz:=false use_gui:=false
```

Planning group: `arm` (`base_link` → `tool0`).

The named `home` state is non-singular (tcp at `[600, 0, 420] mm`, tool down).
Do not use the all-zero pose: `q = 0` is a wrist singularity.
