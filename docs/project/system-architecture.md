# System architecture

## Overview

```text
                 +-----------------------+
                 |        CAD            |
                 | SolidWorks -> STEP/STL|
                 +-----------+-----------+
                             |
              meshes + link lengths / inertials
                             |
                             v
+----------------------------+-----------------------------+
|                  fanuc_cr7ia_l_description               |
|  URDF/xacro  +  meshes  +  rviz  +  ros2_control tags     |
+----+-------------------+------------------+--------------+
     |                   |                  |
     v                   v                  v
+---------+     +-----------------+   +------------------+
|  RViz   |     |   MoveIt 2      |   |  Gazebo Harmonic |
| display |     | moveit_config   |   |  + ros2_control  |
+---------+     +--------+--------+   +--------+---------+
                         |                     |
                         +----------+----------+
                                    |
                                    v
                        +-----------------------+
                        | fanuc_cr7ia_l_bringup |
                        |  sim / demo launches  |
                        +-----------------------+

           matlab/  <-- FK/IK validation, cross-checked with ROS 2
```

## Packages

| Package | Responsibility |
| --- | --- |
| `fanuc_cr7ia_l_description` | URDF/xacro, meshes, RViz config, controller params |
| `fanuc_cr7ia_l_moveit_config` | SRDF, kinematics, joint limits, planning pipelines, MoveIt launch |
| `fanuc_cr7ia_l_gazebo` | Gazebo world, robot spawning, `ros_gz` bridge |
| `fanuc_cr7ia_l_bringup` | Top-level simulation/demo launch composition |

## Data flow

1. CAD exports define geometry; measured link lengths feed the xacro properties.
2. `robot_state_publisher` publishes TF from joint states.
3. MoveIt 2 consumes the description + SRDF for planning.
4. Gazebo simulates dynamics; `gz_ros2_control` exposes controllers; `ros_gz`
   bridges clock and sensor topics.
5. MATLAB kinematics are validated against TF poses.

## Key decisions

See [`decisions/`](decisions/).
