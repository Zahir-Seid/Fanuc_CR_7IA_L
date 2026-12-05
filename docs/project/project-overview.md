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

## Scope

- **In scope:** simulation, kinematics, planning, documentation.
- **Out of scope:** integration with physical hardware (no real-robot driver in
  this repository).

## Success criteria

- [ ] URDF loads and `check_urdf` passes.
- [ ] Forward kinematics in MATLAB matches `tf2` / `robot_state_publisher`.
- [ ] MoveIt 2 can plan and execute a pick-and-place sequence in demo mode.
- [ ] Gazebo simulation spawns the robot and accepts joint trajectory commands.
- [ ] Report and presentation complete.

## Stakeholders / context

Developed as course work for **Introduction to Robotics**; structured to be
reusable as a standalone robotics portfolio project.
