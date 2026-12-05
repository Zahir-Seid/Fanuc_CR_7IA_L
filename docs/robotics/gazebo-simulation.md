# Gazebo simulation

Simulation uses **Gazebo Harmonic** (`gz-sim`) with `ros_gz_sim`,
`ros_gz_bridge` and `gz_ros2_control`.

## Launch

```bash
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py
```

This will:

1. Start `gz sim` with `world/empty.sdf`.
2. Spawn `fanuc_cr7ia_l` from the xacro (with `use_sim:=true`).
3. Start `robot_state_publisher`.
4. Load `joint_state_broadcaster` and `joint_trajectory_controller`.
5. Bridge `/clock` and controller topics.

## Components

| Path | Purpose |
| --- | --- |
| `launch/gazebo.launch.py` | Launch Gazebo + spawn robot + controllers |
| `world/empty.sdf` | Minimal world |
| `config/ros_gz_bridge.yaml` | Topic bridge configuration |
| `description/urdf/fanuc_cr7ia_l.gazebo.xacro` | `ros2_control` + gz plugin |

## ros2_control

The robot is actuated through `gz_ros2_control`. Controllers are configured in
`fanuc_cr7ia_l_description/config/ros2_controllers.yaml`:

- `joint_state_broadcaster`
- `joint_trajectory_controller` (arm)

## Sending a command

```bash
ros2 topic pub --once /joint_trajectory_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  '{joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
    points: [{positions: [0.0, -0.5, 0.8, 0.0, 0.6, 0.0], time_from_start: {sec: 2}}]}'
```

## Troubleshooting

- **Robot not spawning:** check the spawn service and that `use_sim:=true`.
- **No TF:** ensure `robot_state_publisher` is running and `/joint_states` is
  published by the broadcaster.
- **Ichthys/plugin errors:** confirm `ros-jazzy-gz-ros2-control` matches the
  Gazebo Harmonic version in the image.
