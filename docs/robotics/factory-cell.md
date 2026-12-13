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
| 3. Second arm (namespaced duplicate) | not started |
| 4. Cell manager orchestration | not started |

## Findings

- PBR albedo textures on runtime-spawned models do not resolve (the board
  visual disappears); pads are modelled as gold cylinder geometry instead.
- Gazebo camera images are `rgb8`; convert to BGR before OpenCV.
- Velocity control is not a metered conveyor: the board overshoots a timed
  drive and must be stopped from its measured pose (closed loop), or the
  drive node should target the inspection stop point.

## Next steps

1. Add the second arm as a namespaced duplicate (own controllers, MoveIt).
2. Cell manager: conveyor -> A inspects -> handoff -> B sorts.

## Notes

- A stale `gz sim` process from a killed launch keeps serving the old
  world; kill it before relaunching or changes silently do not apply.
- The rendered pad grid needs the camera on the board axis; a 5 cm offset
  cuts the fourth row from the frame.
