# Project overview

## Goal

Build a complete, reproducible model of the **FANUC CR-7iA/L** in simulation,
covering the full pipeline from CAD to motion planning:

1. **CAD** — obtain/model the robot geometry and export STEP/STL.
2. **Kinematics** — derive forward and inverse kinematics, verify in MATLAB.
3. **Description** — build a ROS 2 URDF/xacro with correct frames and inertials.
4. **Manipulation** — configure MoveIt 2 for planning and collision checking.
5. **Simulation** — run the robot in Gazebo Harmonic with `ros2_control`.
6. **Validation** — cross-check MATLAB and ROS 2 results.

Added scope (encouraged by the course): an **industrial PCB inspection and
sorting** demo. An AI inspection stage classifies a board as `PASS`,
`DEFECTIVE` or `REVIEW`; a ROS 2 task layer then uses MoveIt 2 to pick the board
and sort it into the matching bin in Gazebo, with RViz for visualisation.

## Scope

- **In scope:** simulation, kinematics, dynamics/control, planning,
  inspection/sorting pipeline, documentation.
- **Out of scope:** integration with physical hardware (no real-robot driver in
  this repository).

## Success criteria

- [x] CAD model, STEP/STL exports and SW2URDF package are in the repository.
- [x] URDF loads, `check_urdf` passes, and the FK acceptance test matches the DH
      model to 0.0036 mm.
- [x] MATLAB kinematics, dynamics, trajectories, control and the Simulink
      assembly are reproducible from `matlab/run_manuscript.m`.
- [ ] MoveIt 2 can plan and execute a pick-and-place sequence in demo mode.
- [ ] Gazebo Harmonic spawns the robot and accepts joint trajectory commands.
- [ ] Inspection result drives the sorting task (PASS/REJECT/REVIEW bins).
- [ ] Report and presentation complete.

## Stakeholders / context

Developed as course work for **Introduction to Robotics**; structured to be
reusable as a standalone robotics portfolio project.
