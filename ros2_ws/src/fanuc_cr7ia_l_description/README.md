# fanuc_cr7ia_l_description

URDF/xacro description, CAD meshes, RViz configuration and controller
parameters for the FANUC CR-7iA/L (with vacuum end-effector plate).

## Contents

| Path | Purpose |
| --- | --- |
| `urdf/fanuc_cr7ia_l.urdf.xacro` | ROS 2 entry point; includes the model and optional simulation pieces |
| `urdf/cr7ial_cad.urdf` | Corrected CAD-derived model (plain URDF, `check_urdf`/MATLAB friendly) |
| `urdf/fanuc_cr7ia_l.gazebo.xacro` | `ros2_control` + Gazebo Harmonic plugin (`use_sim:=true`) |
| `config/ros2_controllers.yaml` | Controller manager configuration |
| `launch/display.launch.py` | RViz + joint state GUI |
| `launch/robot_state_publisher.launch.py` | TF only |
| `rviz/display.rviz` | RViz layout |
| `meshes/` | `base_link.STL` + `Link1..Link7.STL`, exported from CAD |

## Model

The description is generated from the real SolidWorks assembly (v3):

- six revolute joints `joint_1..joint_6`, plus `joint_vacuum_plate`,
  `joint_tool0` and `joint_tcp`;
- total mass **55.4092 kg** = 55.000 kg robot + 0.4092 kg vacuum plate;
- datasheet joint limits and velocity `8.72665 rad/s` (500 °/s);
- `base_link` is 127 mm above the mounting surface (it is the project frame
  `{0}`); the floor is `z = -0.127` m in `base_link`, which is why the base
  mesh carries a `0 0 -0.127` visual/collision offset and Gazebo spawns the
  robot at `z = 0.127`.

The DH dynamics model used by MATLAB is **not** this file; it lives at the
repository root as `urdf/cr7ial.urdf`. The two agree on forward kinematics to
**0.0036 mm** at `q = [30, 20, -40, 10, 50, -15]°`.

## Usage

```bash
# Build and source the workspace first
colcon build --symlink-install
source install/setup.bash

# RViz + joint state GUI
ros2 launch fanuc_cr7ia_l_description display.launch.py

# TF only / headless
ros2 launch fanuc_cr7ia_l_description display.launch.py use_gui:=false use_rviz:=false
```

Validate the model directly:

```bash
check_urdf "$(ros2 pkg prefix fanuc_cr7ia_l_description)/share/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf"
xacro "$(ros2 pkg prefix fanuc_cr7ia_l_description)/share/fanuc_cr7ia_l_description/urdf/fanuc_cr7ia_l.urdf.xacro" use_sim:=true > /tmp/robot.urdf
```

## Notes

- Inertias are CAD estimates (solid aluminium), not measured values.
- The CAD link frames differ from the DH frames by constant transforms; joint
  axes, mass distribution and `M(q)` are unaffected.
- Keep `meshes/` in sync with [`cad/stl/`](../../../cad/stl/README.md).
