# Factory cell (experiment)

Branch: `experiment/factory-cell`. The goal is a factory-style cell with a
conveyor, two arms (inspection handler + sorter) and camera-driven inspection.

## Design decisions

- **Layout**: two arms split by station. Arm A inspects (presents the board
  under a fixed camera) and hands off; arm B sorts into accept / reject /
  review bins.
- **Vision source**: Gazebo camera images (real rendered frames), not the
  synthetic feeder.
- **Board feed**: conveyor. Gazebo Harmonic has no conveyor-belt system, so
  the board is a model with a `VelocityControl` system driven over
  `/model/board/cmd_vel`.

## Status

| Stage | State |
| --- | --- |
| 1. Factory world + conveyor + camera + arm | done (`factory.launch.py`) |
| 2. Camera-fed inspection | done: closed-loop belt drive, camera aligned with the stop, 12/12 pads, PASS at confidence 1.0 on live frames |
| 3. Second arm (namespaced duplicate) | done: `dual_arm.launch.py` (sim) and `dual_moveit.launch.py` (MoveIt per arm) |
| 4. Cell manager orchestration | done: one full cycle (conveyor -> inspect -> A -> pedestal -> B -> bin) in Gazebo |

## Findings

- PBR albedo textures on runtime-spawned models do not resolve (the board
  visual disappears); pads are modelled as gold cylinder geometry instead.
- Gazebo camera images are `rgb8`; convert to BGR before OpenCV.
- Velocity control is not a metered conveyor: the board overshoots a timed
  drive and must be stopped from its measured pose (closed loop), or the
  drive node should target the inspection stop point.

## Next steps

The core cell runs end to end (`cell.launch.py`). Board variants now
exercise all bins (`variants:=board_ok,board_missing_pad,board_bridge`).
A failed transfer is retried once after clearing the attachment and
returning the arm home.

Validated: three consecutive cycles sorted `board_ok -> accept`,
`board_missing_pad -> reject` and `board_bridge -> reject`.

Remaining polish:

1. Vision-guided picking (below).

## Vacuum attachment (investigated, deferred)

Gazebo's `detachable-joint` system can weld a board to the vacuum plate
(`parent_link` = `link_6`, since the fixed vacuum plate link is lumped into
it during SDF conversion). The plugins initialize and their attach/detach
topics work, but with them present the wrist joint (J5) could not track its
trajectories - the arm stalled around 0.5 rad behind the reference - so they
were reverted. The grasp stays a MoveIt planning-scene attachment.

Findings worth keeping:
- `vacuum_plate` is not a Gazebo link (fixed-joint lumping); use `link_6`.
- the vacuum plate hangs ~55 mm below `tcp`; `SUCTION_OFFSET` accounts for it.
- J5 tracking is the sensitive joint in Gazebo (position-only interface).

## Later work (TODO)

- **Vision-guided picking.** The arm should find the PCB from the camera,
  not assume it is exactly at the stop point. Planned steps:
  1. Board-pose detector node: segment the board, estimate `x, y, yaw`
     (minimum-area rectangle) and `z` from the belt plane, convert pixels
     to metres with the camera intrinsics, transform to `base_link`.
  2. Feed the detected pose into the pick (pre-grasp offset, descend,
     attach) instead of the hard-coded coordinates.
  3. Robustness rules: skip unreachable candidates, retry on a failed
     grasp, route ambiguous detections to review.
  Note: the conveyor driver currently uses Gazebo ground truth
  (`/model/board/pose`); the vision estimate is the honest alternative.

## Cell layout

The belt is L-shaped: an infeed leg along +x, a round quarter-turn corner,
and an outfeed leg along +y with the inspection stop. The two arms stand on
opposite sides of the outfeed (0.9 m apart) with the handoff pedestal past
the belt end and the bins beside arm B.

The board is driven along the path by timed velocity commands
(`VelocityControl` follows the commanded velocity closely). This is
deliberate: the bridged Gazebo pose lags by several seconds, so a
pose-closed drive steers on stale data. The world uses
`real_time_factor 1.0`; with the default "as fast as possible" the wall-clock
timing would overshoot.

## Multi-arm setup

- Each arm runs its own `controller_manager` in a namespace (`/a`, `/b`)
  via the `ros_namespace` xacro argument; `ros2_controllers_dual.yaml`
  holds the namespaced controller parameters.
- TF and joint states are namespaced, so each arm's MoveIt instance sees
  only its own transforms.
- `dual_arm.launch.py`: two arms in the factory world with independent
  controllers. `dual_moveit.launch.py`: adds one `move_group` per arm.
- Verified: a command to A leaves B untouched, and both execute MoveIt
  joint goals independently.

## Notes

- A stale `gz sim` process from a killed launch keeps serving the old
  world; kill it before relaunching or changes silently do not apply.
- The rendered pad grid needs the camera on the board axis; a 5 cm offset
  cuts the fourth row from the frame.
- Belt height matters: at 0.23 m the wrist was nearly singular
  (`|sin q5| = 0.14`) and IK failed; the cell now works at 0.5 m
  (`|sin q5| = 0.72`).
- The position-only controller lags at speed, so the cell moves at 5% speed
  and the controller allows a 0.25 rad goal error with a 2 s settle window.
