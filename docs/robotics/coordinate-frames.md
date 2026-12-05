# Coordinate frames

## Conventions

- Right-handed frames, SI units (metres, radians).
- `REP-103`: `x` forward, `y` left, `z` up.
- Robot base frame is `base_link`; world/odom frame for Gazebo is `world`.

## Frame tree

```text
world
  └─ base_link            (fixed to world in simulation)
       └─ link_1          joint_1 (Z)
            └─ link_2     joint_2 (Y)
                 └─ link_3     joint_3 (Y)
                      └─ link_4     joint_4 (Z)
                           └─ link_5     joint_5 (Y)
                                └─ link_6     joint_6 (Z)
                                     └─ tool0   joint_tool0 (fixed)
```

## Joint axes

| Joint | Axis | Motion |
| --- | --- | --- |
| `joint_1` | Z | Base rotation (yaw) |
| `joint_2` | Y | Shoulder (pitch) |
| `joint_3` | Y | Elbow (pitch) |
| `joint_4` | Z | Forearm roll |
| `joint_5` | Y | Wrist pitch |
| `joint_6` | Z | Flange roll |

> Axis directions are approximate and must be confirmed against the FANUC
> kinematic convention and the CAD model.

## Tool frame

`tool0` is the flange/tool mounting frame. End-effector transforms and grasp
poses should be expressed relative to `tool0`, not `link_6`, so tool changes do
not require editing the robot description.

## Checking frames

```bash
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo base_link tool0
```
