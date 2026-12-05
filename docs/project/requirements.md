# Requirements

## Functional

| ID | Requirement |
| --- | --- |
| FR-01 | The robot model shall represent the FANUC CR-7iA/L as a 6-axis serial manipulator. |
| FR-02 | The URDF shall define the base, six links, six revolute joints and a tool frame. |
| FR-03 | Forward kinematics shall be computable from the joint angles. |
| FR-04 | Inverse kinematics shall be solvable for reachable poses. |
| FR-05 | MoveIt 2 shall plan collision-free motions for the arm group. |
| FR-06 | Gazebo shall simulate the robot with joint trajectory control. |

## Non-functional

| ID | Requirement |
| --- | --- |
| NFR-01 | The environment shall be reproducible (pinned ROS 2 Jazzy image). |
| NFR-02 | The URDF shall pass `check_urdf` in CI. |
| NFR-03 | Documentation shall explain every frame and configuration choice. |
| NFR-04 | The repository shall build with `colcon build` from a clean checkout. |

## Constraints

- ROS 2 **Jazzy** on Ubuntu 24.04.
- Gazebo **Harmonic** (Gazebo Classic is not supported).
- Simulation only — no hardware dependencies.
- GPLv3 license.

## Out of scope

- Real-time control of physical hardware.
- Vision, perception or grasping hardware.
