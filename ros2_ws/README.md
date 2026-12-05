# ROS 2 workspace

A standard colcon workspace containing the project packages.

```text
src/
├── fanuc_cr7ia_l_description/     URDF/xacro, meshes, RViz, controllers
├── fanuc_cr7ia_l_moveit_config/   MoveIt 2 configuration
├── fanuc_cr7ia_l_gazebo/          Gazebo Harmonic world/launch/bridge
└── fanuc_cr7ia_l_bringup/         Top-level launch composition
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch fanuc_cr7ia_l_description display.launch.py
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py
ros2 launch fanuc_cr7ia_l_bringup sim.launch.py
```

`build/`, `install/` and `log/` are generated and git-ignored.
