# Factory cell (experiment)

Branch: `experiment/factory-cell`. The goal is a factory-style cell with a
conveyor, camera-driven inspection and an arm that sorts boards into
accept / reject / review bins.

## Design decisions

- **Layout**: single CR-7iA/L sorter arm at world `(0.85, 1.0)`; an L-shaped
  infeed conveyor with an inspection camera over its stop point; a static
  staging table at the belt end; three sorting bins. The earlier two-arm
  layout (`dual_arm.launch.py`, `dual_moveit.launch.py`) is kept as a
  separate experiment.
- **Vision source**: Gazebo camera images (real rendered frames), not the
  synthetic feeder.
- **Belt drive**: kinematic. The boards are plain dynamic bodies; the
  cell manager moves the active board along the centreline with Gazebo's
  `/world/factory/set_pose` service over gz-transport. The drive follows the
  arc length at 0.15 m/s, so the board stays on the centreline through the
  quarter-turn corner. `VelocityControl` was removed: its per-step velocity
  override fought the physical vacuum weld and ejected the board.
- **Vacuum attachment**: physical Gazebo `DetachableJoint` plugins on
  `link_6` (the fixed `vacuum_plate` is lumped into it by SDF conversion),
  one per board variant, plus the MoveIt planning-scene attachment for
  collision checks. Attach/detach is requested on
  `/vacuum/robot/<board>/attach|detach` and confirmed on
  `/model/<board>/detachable_joint/state`.
- **Board visibility**: `board_ok` starts on the belt; idle variants wait at
  `(6..8, 8, -5)`, below the floor and out of sight. After a decision the
  processed board stays displayed in the chosen bin; two boards sharing the
  reject bin are offset by ±0.04 m along y. The bin floors have collision
  geometry so the boards rest on them.

## Status

| Stage | State |
| --- | --- |
| 1. Factory world + conveyor + camera + arm | done (`factory.launch.py`) |
| 2. Camera-fed inspection | done: live frames, pad grid detection, verdicts and bins |
| 3. Single-arm sorter cell | done (`cell.launch.py`): kinematic belt drive, decision, physical pick/carry/place |
| 4. Three-variant validation | done: 3 consecutive cycles below |

Validated headless:

```bash
ros2 launch fanuc_cr7ia_l_bringup cell.launch.py headless:=true \
    cycles:=3 variants:=board_ok,board_missing_pad,board_bridge
```

Result: `board_ok -> accept`, `board_missing_pad -> reject (missing_pad)`,
`board_bridge -> reject (solder_bridge)`. Each board was welded to the
vacuum plate during transfer (the arm lifts it to ~0.60 m) with its top
~2 mm below the plate face, then released and placed in its bin; final
board centres were `(1.10, 0.55, 0.504)` (accept) and
`(1.10, 0.76 / 0.84, 0.504)` (reject, two boards side by side).
Cycles take ~32-36 s each at 8% joint speed.

## Findings

- Gazebo Harmonic has no metered conveyor belt system. Kinematic `set_pose`
  avoids both the `VelocityControl`/weld conflict and any path corner-cutting.
- gz-sim 8.15's `DetachableJoint` starts with `attachRequested = true`, so
  all three boards are welded to `link_6` as soon as the robot spawns. That
  drags the arm down and fails homing; `cell_manager` releases every
  startup weld and waits for the `detached` state before homing.
- The first publish on a fresh gz-transport topic can be dropped before
  discovery completes. `cell_manager` repeats attach/detach requests until
  the plugin state topic confirms the transition.
- PBR albedo textures on runtime-spawned models do not resolve (the board
  visual disappears); pads are modelled as gold cylinder geometry instead.
- Gazebo camera images are `rgb8`; convert to BGR before OpenCV.
- `vacuum_plate` is not a Gazebo link (fixed-joint lumping); use `link_6`.
- The vacuum plate face is flush with `tcp` (the 33 mm plate spans `tool0`
  to `tcp`), so there is no stand-off below it. The pick puts `tcp`
  `2 mm` above the board top, which makes the welded board sit visually
  against the suction face during carry. `SUCTION_OFFSET` is only the
  attached-board centre offset (`BOARD_SIZE / 2`) for the planning scene.
- J5 tracking is the sensitive joint in Gazebo (position-only interface),
  and the position-only controller lags at speed. The cell runs at 8%
  joint speed in 0.8 rad chunks; this is stable after validating with the
  controller tolerances unchanged.
- Bins close to the arm base (`reject`, `review`) cannot reach the floor
  with the tool pointing down without `link_2` / `link_4` self-collision.
  Release clearance is per bin (`0.02` accept, `0.05` reject, `0.10`
  review) and `place_in_bin` then sets the board onto the bin floor.
- The belts/bins were padded with collision geometry to keep the grasps
  clear.

## Cell layout

The belt is L-shaped: an infeed leg along +x, a round quarter-turn corner
(`CORNER = (0.2, 0.15)`, radius 0.15), and an outfeed leg along +y with the
inspection stop at y = 0.75. The staging table is at y = 1.13, and the bins
are centred at x = 1.10 with y = 0.55 / 0.80 / 1.05.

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
- Presentation study guide (separate task).

## Notes

- A stale `gz sim` process from a killed launch keeps serving the old
  world; kill it before relaunching or changes silently do not apply.
- The rendered pad grid needs the camera on the board axis; a 5 cm offset
  cuts the fourth row from the frame.
- Belt height matters: at 0.23 m the wrist was nearly singular
  (`|sin q5| = 0.14`) and IK failed; the cell works at 0.5 m.
- The earlier two-arm setup runs each arm's own `controller_manager` in a
  namespace via `ros_namespace`, with `ros2_controllers_dual.yaml`.
