# Requirements

## Functional

| ID | Requirement |
| --- | --- |
| FR-01 | The robot model shall represent the FANUC CR-7iA/L as a 6-axis serial manipulator. |
| FR-02 | The URDF shall define the base, six links, six revolute joints, `tool0`, `tcp` and the vacuum plate, with CAD-derived meshes. |
| FR-03 | Forward kinematics shall be computable from the joint angles and match the DH model to 0.01 mm at the acceptance pose. |
| FR-04 | Inverse kinematics shall be solvable for reachable poses. |
| FR-05 | MoveIt 2 shall plan collision-free motions for the arm group using the datasheet joint limits. |
| FR-06 | Gazebo Harmonic shall simulate the robot with joint trajectory control via `gz_ros2_control`. |
| FR-07 | A PCB inspection stage shall produce `PASS` / `DEFECTIVE` / `REVIEW` with defect locations. |
| FR-08 | A sorting task shall pick a board and place it in the matching ACCEPT / REJECT / REVIEW bin. |

## Non-functional

| ID | Requirement |
| --- | --- |
| NFR-01 | The environment shall be reproducible (pinned ROS 2 Jazzy image). |
| NFR-02 | The URDF shall pass `check_urdf` in CI. |
| NFR-03 | Documentation shall explain every frame and configuration choice. |
| NFR-04 | The repository shall build with `colcon build` from a clean checkout. |
| NFR-05 | Copyrighted FANUC manuals shall not be committed. |

## Constraints

- ROS 2 **Jazzy** on Ubuntu 24.04.
- Gazebo **Harmonic** (Gazebo Classic is not supported).
- Simulation only — no hardware dependencies.
- GPLv3 license.
- Target false-negative rate for defect detection is the primary inspection
  metric (missing a defect is the costly error).

## Out of scope

- Real-time control of physical hardware.
- Physical camera, conveyor or pneumatic hardware.
