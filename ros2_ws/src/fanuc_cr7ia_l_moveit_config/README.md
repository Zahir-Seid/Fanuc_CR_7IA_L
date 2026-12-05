# fanuc_cr7ia_l_moveit_config

MoveIt 2 configuration for the FANUC CR-7iA/L.

> This is a **scaffold** configuration. For a fully validated setup, regenerate
> it with the MoveIt Setup Assistant:
>
> ```bash
> ros2 launch moveit_setup_assistant setup_assistant.launch.py
> ```

## Contents

| Path | Purpose |
| --- | --- |
| `config/fanuc_cr7ia_l.srdf` | Planning groups, end effector, collision pairs |
| `config/joint_limits.yaml` | Velocity/acceleration limits |
| `config/kinematics.yaml` | KDL IK solver |
| `config/moveit_controllers.yaml` | Trajectory execution |
| `config/ompl_planning.yaml` | OMPL planning pipeline |
| `config/pilz_cartesian_limits.yaml` | Pilz Cartesian limits (loaded with default pipelines) |
| `.setup_assistant` | Lets `MoveItConfigsBuilder` locate the URDF/SRDF |
| `launch/move_group.launch.py` | Launch `move_group` only |
| `launch/demo.launch.py` | RViz + MoveIt demo |

## Usage

```bash
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py
```

Planning group: `arm` (`base_link` → `tool0`).
