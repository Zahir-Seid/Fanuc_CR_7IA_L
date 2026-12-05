# FANUC CR-7iA/L — Robotics Project

This repository documents and implements a complete robotics pipeline for the
**FANUC CR-7iA/L** collaborative robot: CAD source files, kinematic analysis in
MATLAB, a ROS 2 robot description, MoveIt 2 configuration, and a Gazebo
simulation.

The project is developed as part of an **Introduction to Robotics** course and
is structured so that the individual artifacts (CAD, MATLAB, ROS 2) can be
reused independently.

## Robot

| Property | Value |
| --- | --- |
| Model | FANUC CR-7iA/L |
| Type | 6-axis collaborative robot |
| Payload | 7 kg |
| Reach | ~911 mm |
| Use in this repo | Simulation only (no hardware integration) |

> Kinematic and inertial values in the URDF are **approximate** and are being
> replaced with measurements derived from the CAD model. See
> [`docs/robotics/robot-description.md`](docs/robotics/robot-description.md).

## Repository layout

```text
.
├── cad/          CAD source and exports (SolidWorks, STEP, STL, renders)
├── docker/       Reproducible ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 image
├── .devcontainer/VS Code / Codespaces development container
├── docs/         Project, robotics, coursework and reference documentation
├── matlab/       Forward/inverse kinematics, transforms and validation
├── ros2_ws/      colcon workspace (description, MoveIt, Gazebo, bringup)
└── scripts/      Helper scripts (URDF checks, launch wrappers)
```

## Prerequisites

- **ROS 2 Jazzy** (Ubuntu 24.04) — see [`docs/robotics/ros2-setup.md`](docs/robotics/ros2-setup.md)
- **Gazebo Harmonic** and **MoveIt 2** (installed by the Docker image / devcontainer)
- Optional: MATLAB (for the `matlab/` analyses), SolidWorks (for `cad/solidworks/`)

The recommended way to get a fully working environment is the container:

```bash
docker build -t fanuc-cr7ia-l:jazzy -f docker/Dockerfile .
docker run --rm -it --network host \
  -v "$PWD":/workspaces/Fanuc_CR_7IA_L \
  fanuc-cr7ia-l:jazzy
```

or open the repository in VS Code and **Reopen in Container** (`.devcontainer/`).

## Quickstart

```bash
# Build the workspace
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# Visualise the robot in RViz
ros2 launch fanuc_cr7ia_l_description display.launch.py

# Gazebo simulation
ros2 launch fanuc_cr7ia_l_gazebo gazebo.launch.py

# MoveIt 2 demo
ros2 launch fanuc_cr7ia_l_moveit_config demo.launch.py
```

## Documentation

- [Project overview](docs/project/project-overview.md)
- [System architecture](docs/project/system-architecture.md)
- [Robot description](docs/robotics/robot-description.md)
- [Coordinate frames](docs/robotics/coordinate-frames.md)
- [MoveIt configuration](docs/robotics/moveit-configuration.md)
- [Gazebo simulation](docs/robotics/gazebo-simulation.md)
- [Validation](docs/robotics/validation.md)
- [Bibliography](docs/references/bibliography.md)

## License

This project is licensed under the **GNU General Public License v3.0** — see
[`LICENSE`](LICENSE). You are free to use, study, share and modify it; if you
distribute a modified version, it must remain under the GPLv3.

## Acknowledgements

- FANUC for the CR-7iA/L documentation and specifications.
- The ROS 2, MoveIt 2, Gazebo and ros-industrial communities.
