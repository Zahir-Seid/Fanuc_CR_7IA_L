# fanuc_cr7ia_l_bringup

Top-level launch composition that ties the description, Gazebo and MoveIt
packages together.

## Usage

```bash
cd ros2_ws && source install/setup.bash

# Full stack: Gazebo + controllers + move_group + RViz
ros2 launch fanuc_cr7ia_l_bringup sim.launch.py

# Headless: Gazebo server + move_group, no RViz
ros2 launch fanuc_cr7ia_l_bringup sim.launch.py headless:=true use_rviz:=false

# Simulation only
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py
```

`use_sim_time` is enabled across the stack. MoveIt consumes the
`joint_trajectory_controller` exposed by `gz_ros2_control`, and RViz opens with
the MotionPlanning panel (`fanuc_cr7ia_l_moveit_config/rviz/moveit.rviz`).
