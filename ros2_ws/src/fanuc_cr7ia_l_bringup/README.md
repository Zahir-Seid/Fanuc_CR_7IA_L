# fanuc_cr7ia_l_bringup

Top-level launch composition that ties the description, Gazebo and MoveIt
packages together.

## Usage

```bash
# Full simulation: Gazebo + controllers + MoveIt move_group
ros2 launch fanuc_cr7ia_l_bringup sim.launch.py

# Simulation only
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py
```

> This is a scaffold. Controller and planning integration between Gazebo and
> MoveIt may need tuning once the final URDF and controller configuration are
> validated.
