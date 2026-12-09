# Gazebo simulation

Simulation uses **Gazebo Harmonic** (`gz-sim`) with `ros_gz_sim`,
`ros_gz_bridge` and `gz_ros2_control`.

## Launch

```bash
cd ros2_ws && source install/setup.bash
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py

# Headless (server only; useful on a machine without a display)
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py headless:=true

# Full stack: Gazebo + controllers + MoveIt + RViz
ros2 launch fanuc_cr7ia_l_bringup sim.launch.py

# Full stack + scripted pick-and-place demo
ros2 launch fanuc_cr7ia_l_demo pick_place.launch.py headless:=true use_rviz:=false
```

## What the launch does

1. Starts `gz sim` with `world/empty.sdf` (GUI, or `-s` when `headless:=true`).
2. Sets `GZ_SIM_RESOURCE_PATH` so `package://` mesh URIs resolve from the
   install share directory, and `GZ_SIM_SYSTEM_PLUGIN_PATH` so the
   `gz_ros2_control` system plugin is found.
3. Starts `robot_state_publisher` with `use_sim:=true`.
4. Spawns `fanuc_cr7ia_l` at **`z = 0.127`** — `base_link` is 127 mm above the
   mounting surface, so this puts the base on the ground plane.
5. Bridges `/clock`.
6. Loads `joint_state_broadcaster` and `joint_trajectory_controller`.

## Components

| Path | Purpose |
| --- | --- |
| `launch/gazebo.launch.py` | Launch Gazebo + spawn robot + controllers |
| `world/empty.sdf` | Minimal world with ground plane and light |
| `config/ros_gz_bridge.yaml` | Reference topic bridge configuration |
| `description/urdf/fanuc_cr7ia_l.gazebo.xacro` | `ros2_control` + gz plugin |

## ros2_control

Actuated through `gz_ros2_control`. Controllers are configured in
`fanuc_cr7ia_l_description/config/ros2_controllers.yaml`:

- `joint_state_broadcaster`
- `joint_trajectory_controller` (position interface, `FollowJointTrajectory`)

The controller uses `interpolation_method: none`: cubic splines overshoot
the waypoints on this arm (joint 5 swung 0.09 rad past the target) and trip
the controller's own path tolerance. The trajectory tolerance is `0.3 rad`
because the position-only Gazebo interface lags the reference by up to
`~0.22 rad` on the wrist during point-to-point moves.

## Sending a command

```bash
ros2 topic pub --once /joint_trajectory_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  '{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
    points: [{positions: [0.0, 0.4, 0.2, 0.0, 1.0, 0.0],
              time_from_start: {sec: 3}}]}'
```

## Troubleshooting

- **Robot not spawning:** wait for `robot_state_publisher`; the spawn is
  delayed 3 s deliberately. Confirm `/robot_description` exists.
- **Base sinks into the floor:** ensure the spawn argument is `-z 0.127`
  (the floor is `z = -0.127` in `base_link`).
- **No TF / controllers:** confirm `/joint_states` is published by the
  broadcaster and `/controller_manager` exists.
- **Plugin errors:** confirm `ros-jazzy-gz-ros2-control` matches Gazebo
  Harmonic; check `GZ_SIM_SYSTEM_PLUGIN_PATH` includes `/opt/ros/jazzy/lib`.
- **`No 3D sensor plugin(s)` warning** comes from `move_group`, not Gazebo, and
  is harmless.
