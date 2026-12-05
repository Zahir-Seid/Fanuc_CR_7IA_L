# fanuc_cr7ia_l_description

URDF/xacro description, RViz configuration and controller parameters for the
FANUC CR-7iA/L.

## Contents

| Path | Purpose |
| --- | --- |
| `urdf/fanuc_cr7ia_l.urdf.xacro` | Main robot model |
| `urdf/common/properties.xacro` | Link offsets, masses, limits |
| `urdf/common/materials.xacro` | Colours |
| `urdf/fanuc_cr7ia_l.gazebo.xacro` | `ros2_control` + Gazebo plugin |
| `config/ros2_controllers.yaml` | Controller manager configuration |
| `launch/display.launch.py` | RViz + joint state GUI |
| `launch/robot_state_publisher.launch.py` | TF only |
| `rviz/display.rviz` | RViz layout |
| `meshes/` | Link meshes exported from CAD |

## Usage

```bash
ros2 launch fanuc_cr7ia_l_description display.launch.py
ros2 launch fanuc_cr7ia_l_description display.launch.py use_gui:=false use_rviz:=false
```

## Notes

- Geometry is currently primitive placeholders; replace with CAD meshes.
- Link offsets are approximate — see `docs/robotics/robot-description.md`.
