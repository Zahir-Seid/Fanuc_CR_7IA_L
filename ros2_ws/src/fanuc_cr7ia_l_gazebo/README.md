# fanuc_cr7ia_l_gazebo

Gazebo **Harmonic** (`gz-sim`) simulation assets for the FANUC CR-7iA/L.

## Contents

| Path | Purpose |
| --- | --- |
| `launch/gazebo.launch.py` | Start Gazebo, spawn the robot, load controllers |
| `world/empty.sdf` | Minimal world with a ground plane and light |
| `config/ros_gz_bridge.yaml` | Reference `ros_gz_bridge` configuration |

## Usage

```bash
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py
```

The launch:

1. starts `gz sim`,
2. starts `robot_state_publisher` (with `use_sim:=true`),
3. spawns the robot from `/robot_description`,
4. bridges `/clock`,
5. spawns `joint_state_broadcaster` and `joint_trajectory_controller`.

> Gazebo Classic (`gazebo_ros`) is **not** used — this is Harmonic via `ros_gz`.
