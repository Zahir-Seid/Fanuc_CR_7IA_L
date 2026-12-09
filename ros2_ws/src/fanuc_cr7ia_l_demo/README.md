# fanuc_cr7ia_l_demo

Scripted pick-and-place demos that exercise the full stack: MoveIt 2
planning, `joint_trajectory_controller` execution, and Gazebo Harmonic
simulation.

## Contents

| Path | Purpose |
| --- | --- |
| `scripts/pick_place_demo.py` | Workcell setup + pick/lift/transport/place sequence |
| `launch/pick_place.launch.py` | Starts the simulation stack, then the demo |

## Usage

```bash
cd ros2_ws && source install/setup.bash

# Full stack with Gazebo GUI and RViz
ros2 launch fanuc_cr7ia_l_demo pick_place.launch.py

# Headless (no Gazebo GUI, no RViz)
ros2 launch fanuc_cr7ia_l_demo pick_place.launch.py headless:=true use_rviz:=false

# Choose the destination bin: accept, reject or review
ros2 launch fanuc_cr7ia_l_demo pick_place.launch.py bin:=reject
```

Or run the demo against an already running simulation:

```bash
ros2 run fanuc_cr7ia_l_demo pick_place_demo.py --bin accept
```

## What it does

1. Adds a table, a PCB and three sorting bins to the MoveIt planning scene.
2. Moves to the non-singular `home` state.
3. Approaches and descends to the PCB, attaches it to `tcp` (virtual
   suction), lifts it.
4. Transports it above the chosen bin, places it, detaches it and retreats.
5. Returns `home`.

Motion uses the Pilz `PTP` planner when the point-to-point path is valid and
falls back to OMPL `RRTConnect` otherwise.

The grasp is a planning-scene attachment: it affects MoveIt collision
checking, not Gazebo physics.
