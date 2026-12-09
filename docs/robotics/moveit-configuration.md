# MoveIt 2 configuration

The MoveIt configuration lives in
[`ros2_ws/src/fanuc_cr7ia_l_moveit_config`](../../ros2_ws/src/fanuc_cr7ia_l_moveit_config).
It is built against the CAD-derived URDF
(`fanuc_cr7ia_l_description/urdf/fanuc_cr7ia_l.urdf.xacro`) via
`.setup_assistant`.

## Key files

| File | Purpose |
| --- | --- |
| `config/fanuc_cr7ia_l.srdf` | Planning group `arm`, end effector, collision pairs, named states |
| `config/joint_limits.yaml` | Datasheet velocity limit `8.72665 rad/s`; acceleration is an assumption |
| `config/kinematics.yaml` | KDL IK solver settings |
| `config/moveit_controllers.yaml` | `joint_trajectory_controller` (`FollowJointTrajectory`) |
| `config/ompl_planning.yaml` | OMPL pipeline in the MoveIt 2.12 `planning_plugins` list format |
| `config/pilz_cartesian_limits.yaml` | Pilz Cartesian limits |
| `rviz/moveit.rviz` | RViz layout with the MotionPlanning panel |
| `launch/demo.launch.py` | RViz + MoveIt demo (mock joint state) |
| `launch/move_group.launch.py` | `move_group` only (used by Gazebo bringup) |

## Planning group and states

- Group `arm`: chain `base_link` → `tool0`.
- `home`: tcp at `[600, 0, 420] mm`, tool pointing down,
  `q = [0, 0.41787, 0.15740, 0, 0.99552, 0] rad`, `|sin q5| = 0.84`.
- `ready`: `q = [0, -0.5, 0.8, 0, 0.6, 0] rad`.
- **Do not use all-zero joints as home:** `q = 0` is a wrist singularity.

## Launch

```bash
cd ros2_ws && source install/setup.bash
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py
```

Use the Motion Planning panel in RViz to plan and execute. For headless checks:

```bash
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py \
  use_rviz:=false use_gui:=false
```

## Validation

`move_group` exposes `/compute_fk`, `/compute_ik` and `/plan_kinematic_path`.
The FK check at `q = [30, 20, -40, 10, 50, -15]°` returns
`[0.55946, 0.33529, 0.88088] m` for `tool0`, matching the DH model.

```bash
ros2 service call /compute_fk moveit_msgs/srv/GetPositionFK \
  "{header: {frame_id: 'base_link'}, fk_link_names: ['tool0'],
    robot_state: {joint_state: {
      name: ['joint_1','joint_2','joint_3','joint_4','joint_5','joint_6'],
      position: [0.5235988, 0.3490659, -0.6981317, 0.1745329, 0.8726646, -0.2617994]}}}"
```

## Notes

- Collision checking uses the default FCL backend with the CAD meshes.
- Controller names must match `fanuc_cr7ia_l_description/config/ros2_controllers.yaml`.
- The `No 3D sensor plugin(s) defined for octomap` warning is harmless in this
  project (there is no octomap sensor).
