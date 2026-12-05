# Robot description

The robot model lives in
[`ros2_ws/src/fanuc_cr7ia_l_description`](../../ros2_ws/src/fanuc_cr7ia_l_description).

## Kinematic chain

```text
base_link
  └─ joint_1 (Z)  → link_1
       └─ joint_2 (Y)  → link_2
            └─ joint_3 (Y)  → link_3
                 └─ joint_4 (Z)  → link_4
                      └─ joint_5 (Y)  → link_5
                           └─ joint_6 (Z)  → link_6
                                └─ joint_tool0 (fixed) → tool0
```

## Files

| File | Purpose |
| --- | --- |
| `urdf/fanuc_cr7ia_l.urdf.xacro` | Main model, assembled from parts |
| `urdf/common/properties.xacro` | Link lengths, masses, joint limits |
| `urdf/common/materials.xacro` | Colours/materials |
| `urdf/fanuc_cr7ia_l.gazebo.xacro` | `ros2_control` + Gazebo plugins |
| `config/ros2_controllers.yaml` | Controller manager configuration |
| `launch/display.launch.py` | RViz + joint state publisher GUI |
| `rviz/display.rviz` | RViz layout |

## CAD → mesh synchronisation

1. Model or import the robot in `cad/solidworks/`.
2. Export each link as **STL** (millimetres → metres on import) into `cad/stl/`.
3. Copy the per-link STL files into
   `ros2_ws/src/fanuc_cr7ia_l_description/meshes/`.
4. Reference them from the xacro, e.g.
   `<mesh filename="package://fanuc_cr7ia_l_description/meshes/link_2.stl"/>`.

Do not symlink meshes — they must live inside the package so `ros2 pkg`
installation works.

## Approximate dimensions

> Replace these with values measured from CAD. Units are metres.

| Parameter | Value |
| --- | --- |
| Base height | 0.15 |
| Shoulder offset (J1→J2) | 0.20 |
| Upper arm (J2→J3) | 0.34 |
| Forearm (J3→J4) | 0.40 |
| Wrist (J4→J6) | 0.10 |
| Approx. reach | ~0.90 |

## Validating the model

```bash
xacro ros2_ws/src/fanuc_cr7ia_l_description/urdf/fanuc_cr7ia_l.urdf.xacro > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
```

> **Expected warning:** `robot_state_publisher` / KDL prints
> *"The root link base_link has an inertia specified…"*. This is harmless for a
> manipulator — KDL simply ignores the root-link inertia. `base_link` remains the
> root so the robot spawns correctly in Gazebo.
