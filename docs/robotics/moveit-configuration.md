# MoveIt 2 configuration

The MoveIt configuration lives in
[`ros2_ws/src/fanuc_cr7ia_l_moveit_config`](../../ros2_ws/src/fanuc_cr7ia_l_moveit_config).

> The configuration in this repository is a **scaffold**. For a fully validated
> setup, regenerate it with the MoveIt Setup Assistant against the final URDF:
>
> ```bash
> ros2 launch moveit_setup_assistant setup_assistant.launch.py
> ```

## Key files

| File | Purpose |
| --- | --- |
| `config/fanuc_cr7ia_l.srdf` | Planning groups, end effector, collision pairs |
| `config/joint_limits.yaml` | Velocity/acceleration limits |
| `config/kinematics.yaml` | IK solver (KDL) settings |
| `config/moveit_controllers.yaml` | Trajectory execution via `ros2_control` |
| `config/ompl_planning.yaml` | Planning pipeline parameters |
| `config/pilz_cartesian_limits.yaml` | Pilz Cartesian limits |
| `.setup_assistant` | Locates the URDF/SRDF for `MoveItConfigsBuilder` |
| `launch/move_group.launch.py` | Starts `move_group` |
| `launch/demo.launch.py` | RViz + MoveIt demo (no Gazebo) |

## Launch

```bash
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py
```

Use the Motion Planning panel in RViz to plan and execute trajectories.

## Notes

- The planning group is `arm` (chain `base_link` → `tool0`).
- Collision checking uses the default FCL backend.
- Controller names must match `config/ros2_controllers.yaml` in the
  description package.
