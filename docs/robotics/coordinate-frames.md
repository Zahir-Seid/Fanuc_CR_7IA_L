# Coordinate frames

## Conventions

- Right-handed frames, SI units in ROS (metres, radians). MATLAB uses mm/rad.
- `REP-103`: `x` forward, `y` left, `z` up.
- Robot base frame is `base_link`, which is **0.127 m above the mounting
  surface** on the J1 axis (it is the project frame `{0}`).
- The mounting surface / floor is therefore at **`z = -0.127` m in
  `base_link`**. This is why the base mesh carries a `0 0 -0.127` visual and
  collision offset, and why the robot is spawned at `z = 0.127` in Gazebo.
- World/simulation frame is `world`.

## Frame tree

```text
world
  └─ base_link                         (fixed to world in simulation)
       └─ link_1                       joint_1 (Z)
            └─ link_2                  joint_2 (Y)
                 └─ link_3             joint_3 (Y)
                      └─ link_4        joint_4 (X)
                           └─ link_5   joint_5 (Y)
                                └─ link_6   joint_6 (X)
                                     ├─ tool0            joint_tool0 (fixed)
                                     │    └─ tcp        joint_tcp (fixed)
                                     └─ vacuum_plate    joint_vacuum_plate (fixed)
```

## Joint axes

Axis directions are the **base-frame** directions at the zero pose (verified
from `cr7ial_cad.urdf`):

| Joint | Axis at q = 0 | Motion |
| --- | --- | --- |
| `joint_1` | +Z | base yaw |
| `joint_2` | +Y | shoulder pitch |
| `joint_3` | +Y | elbow pitch |
| `joint_4` | +X | forearm roll |
| `joint_5` | +Y | wrist pitch |
| `joint_6` | +X | flange roll |

The URDF stores these in the CAD link frames with constant rotations; the
base-frame directions above are what matters for kinematics and planning.

## Tool frames

| Frame | Meaning |
| --- | --- |
| `link_6` | last moving link (CAD flange part) |
| `tool0` | flange/tool mounting frame; tool axis = +X at zero |
| `tcp` | tool centre point, **33 mm** beyond `tool0` along the tool axis |
| `vacuum_plate` | 0.4092 kg vacuum end-effector plate |

Express grasp and scan poses relative to `tool0`/`tcp`, not `link_6`, so a tool
change does not require rewriting the robot description.

## Re-zeroing

The CAD assembly is modelled in a different pose from the project zero. The
corrected URDF already applies the re-zero, so `q = 0` in the URDF is the same
L-pose as `q = 0` in the MATLAB/DH model:

- upper arm vertical, forearm forward;
- flange at `[550, 0, 805] mm` in frame `{0}`;
- **wrist singularity** at `q5 = 0` — do not use the zero pose as a MoveIt home
  state. The demo home is `[600, 0, 420] mm`.

## Checking frames

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo base_link tool0
```
