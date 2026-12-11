# fanuc_cr7ia_l_gazebo

Gazebo **Harmonic** (`gz-sim`) simulation assets for the FANUC CR-7iA/L.

## Contents

| Path | Purpose |
| --- | --- |
| `launch/gazebo.launch.py` | Start Gazebo, spawn the robot, load controllers (world/spawn pose are launch arguments) |
| `launch/factory.launch.py` | Factory cell: conveyor world, arm beside the belt, camera bridge |
| `world/empty.sdf` | Minimal world with a ground plane and light |
| `world/factory.sdf` | Infeed conveyor with a PCB carrier, inspection camera gantry and sorting bins |
| `config/ros_gz_bridge.yaml` | Reference `ros_gz_bridge` configuration |

## Usage

```bash
cd ros2_ws && source install/setup.bash
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py

# Server only, no GUI
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py headless:=true
```

The launch:

1. starts `gz sim` (GUI or `-s` when `headless:=true`),
2. sets `GZ_SIM_RESOURCE_PATH` / `GZ_SIM_SYSTEM_PLUGIN_PATH`,
3. starts `robot_state_publisher` (with `use_sim:=true`),
4. spawns the robot from `/robot_description` at `z = 0.127`,
5. bridges `/clock`,
6. spawns `joint_state_broadcaster` and `joint_trajectory_controller`.

> Gazebo Classic (`gazebo_ros`) is **not** used — this is Harmonic via `ros_gz`.
