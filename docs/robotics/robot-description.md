# Robot description

The ROS 2 model lives in
[`ros2_ws/src/fanuc_cr7ia_l_description`](../../ros2_ws/src/fanuc_cr7ia_l_description).
It is generated from the real SolidWorks assembly (CAD v3), not from
placeholders.

## Kinematic chain

```text
base_link                         (mounting surface)
  └─ joint_1 (Z)  → link_1        base yaw
       └─ joint_2 (Y)  → link_2   shoulder pitch
            └─ joint_3 (Y)  → link_3   elbow pitch
                 └─ joint_4 (X)  → link_4   forearm roll
                      └─ joint_5 (Y)  → link_5   wrist pitch
                           └─ joint_6 (X)  → link_6   flange roll
                                ├─ joint_tool0 (fixed) → tool0
                                │    └─ joint_tcp (fixed) → tcp
                                └─ joint_vacuum_plate (fixed) → vacuum_plate
```

Axis directions are the base-frame directions at `q = 0` (verified from the
URDF). The CAD link frames differ from the DH frames by constant transforms,
but the joint axes and `M(q)` are unaffected.

## Files

| File | Purpose |
| --- | --- |
| `urdf/fanuc_cr7ia_l.urdf.xacro` | ROS 2 entry point; includes the model and optional simulation pieces |
| `urdf/cr7ial_cad.urdf` | corrected CAD-derived model (plain URDF) |
| `urdf/fanuc_cr7ia_l.gazebo.xacro` | `ros2_control` + Gazebo Harmonic plugin (`use_sim:=true`) |
| `config/ros2_controllers.yaml` | controller manager configuration |
| `launch/display.launch.py` | RViz + joint state publisher GUI |
| `launch/robot_state_publisher.launch.py` | TF only |
| `rviz/display.rviz` | RViz layout |
| `meshes/` | `base_link.STL` + `Link1..Link7.STL` |

## Model values (CAD v3)

| Quantity | Value |
| --- | --- |
| Total mass | **55.4092 kg** = 55.000 kg robot + 0.4092 kg vacuum plate |
| Payload | 7 kg |
| Reach | 911 mm |
| Repeatability | ±0.01 mm (ISO 9283) |
| Base frame | `base_link` is 0.127 m above the mounting surface; the floor is `z = -0.127` m in `base_link` |
| Zero pose | upper arm vertical, forearm forward; flange `[550, 0, 805] mm` |
| Joint limits | J1 ±170°, J2 −66..+100°, J3 −244..+139°, J4 ±190°, J5 ±120°, J6 ±360° |
| Joint speed | 500 °/s = 8.72665 rad/s |
| Effort limits | 150/300/150/50/50/30 N·m (project assumptions) |
| Inertias | CAD estimates assuming solid aluminium — not measured |

## Two URDFs

| File | Role |
| --- | --- |
| `ros2_ws/src/fanuc_cr7ia_l_description/urdf/cr7ial_cad.urdf` | CAD-derived ROS/Gazebo model (visuals, collision, planning) |
| `urdf/cr7ial.urdf` (repo root) | DH dynamics model used by MATLAB |

Both reproduce the reference pose `q = [30, 20, -40, 10, 50, -15]°` as
`[559.46, 335.29, 880.88] mm` (agreement **0.0036 mm**).

## CAD → mesh synchronisation

1. Model or edit the robot in `cad/solidworks/`.
2. Export each link as **STL** into `cad/stl/`.
3. Copy the per-link STL files into
   `ros2_ws/src/fanuc_cr7ia_l_description/meshes/`.
4. Update `urdf/cr7ial_cad.urdf` mesh references if names change, e.g.
   `<mesh filename="package://fanuc_cr7ia_l_description/meshes/Link2.STL"/>`.

Do not symlink meshes — they must live inside the package so `ros2 pkg`
installation works.

## Validating the model

```bash
cd ros2_ws
colcon build --symlink-install && source install/setup.bash
SHARE=$(ros2 pkg prefix fanuc_cr7ia_l_description)/share/fanuc_cr7ia_l_description

check_urdf "$SHARE/urdf/cr7ial_cad.urdf"
xacro "$SHARE/urdf/fanuc_cr7ia_l.urdf.xacro" use_sim:=true > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
```

FK acceptance test: at `q = [30, 20, -40, 10, 50, -15]°`, `tool0` must be at
`[559.46, 335.29, 880.88] mm` (tolerance 0.01 mm). See
[`validation.md`](validation.md).
