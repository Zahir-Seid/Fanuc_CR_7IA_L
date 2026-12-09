# System architecture

## Overview

```text
                 +-----------------------+
                 |        CAD v3         |
                 | SolidWorks -> STEP/STL|
                 +-----------+-----------+
                             |
              meshes + CAD URDF + inertials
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

  Inspection pipeline (added scope)
  board_feeder -> inspection_node -> decision_node -> sorting_manager
                                                  -> MoveIt 2 pick/place

  matlab/  <-- FK/IK/dynamics reference, cross-checked with ROS 2
  urdf/cr7ial.urdf  <-- DH dynamics model used by MATLAB
```

## Two model sources

| Source | File | Used by |
| --- | --- | --- |
| CAD-derived model | `ros2_ws/src/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf` | ROS 2, RViz, MoveIt 2, Gazebo |
| DH dynamics model | `urdf/cr7ial.urdf` | MATLAB kinematics/dynamics/control |

They agree on forward kinematics to **0.0036 mm** at the reference pose. Keep
both in sync with the values in [`../GUIDE.md`](../GUIDE.md).

## Packages

| Package | Responsibility |
| --- | --- |
| `fanuc_cr7ia_l_description` | URDF/xacro, CAD meshes, RViz config, controller params |
| `fanuc_cr7ia_l_moveit_config` | SRDF, kinematics, joint limits, planning pipelines, MoveIt launch |
| `fanuc_cr7ia_l_gazebo` | Gazebo world, robot spawning, `ros_gz` bridge |
| `fanuc_cr7ia_l_bringup` | Top-level simulation/demo launch composition |
| `fanuc_cr7ia_l_demo` | Pick-and-place motion library and scripted demo |
| `fanuc_cr7ia_l_interfaces` | Pipeline messages (`InspectionResult`, `SortCommand`) |
| `fanuc_cr7ia_l_pipeline` | Feeder, inspection, decision and sorting nodes |

## Data flow

1. CAD exports define geometry; the corrected CAD URDF feeds the description
   package (URIs rewritten to the package) and the STLs are installed with it.
2. `robot_state_publisher` publishes TF from joint states.
3. MoveIt 2 consumes the description + SRDF for planning.
4. Gazebo simulates dynamics; `gz_ros2_control` exposes controllers; `ros_gz`
   bridges clock and sensor topics.
5. MATLAB kinematics/dynamics are validated against the ROS 2 model.

## Inspection / sorting pipeline

```text
board_feeder ──image──> inspection_node ──InspectionResult──> decision_node
                                                                    │
                                          PASS / DEFECTIVE / REVIEW │
                                                                    v
                                                            sorting_manager
                                                                    │
                                                                    v
                                                        MoveIt 2 pick + place
                                                        ACCEPT / REJECT / REVIEW
```

The implemented `InspectionResult` carries `board_id`, `verdict`,
`confidence`, `defect_type`, `defect_location` and `report`. The decision rule
is threshold-based (verdict mapping plus a confidence floor); see
[`../robotics/pcb-sorting-pipeline.md`](../robotics/pcb-sorting-pipeline.md)
and [`../GUIDE.md`](../GUIDE.md) §6.

## Key decisions

See [`decisions/`](decisions/).
