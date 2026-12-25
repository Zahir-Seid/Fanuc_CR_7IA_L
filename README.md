# FANUC CR-7iA/L — Robotics Project

This repository documents and implements a complete robotics pipeline for the
**FANUC CR-7iA/L** collaborative robot: CAD source files, kinematic and dynamic
analysis in MATLAB, a ROS 2 robot description, MoveIt 2 configuration, and a
Gazebo simulation.

The project is developed as part of an **Introduction to Robotics** course and
is structured so that the individual artifacts (CAD, MATLAB, ROS 2) can be
reused independently.

> **Start here:** [`docs/GUIDE.md`](docs/GUIDE.md) holds the authoritative model
> data, conventions, decisions and current status.

## Quick start

Run the Gazebo factory cell with the real-dataset inspection presentation:

```bash
./start.sh [bare|solder]   # bash
./start.zsh [bare|solder]  # zsh
```

The PCB travels to the inspection stop, one real dataset photo is shown and
inspected in the Inspection Camera panel, and the arm sorts the board into the
decided bin. Requires the ROS 2 Jazzy environment, a built `ros2_ws` and the
local weights/datasets under `Local/` (see
[`docs/robotics/factory-cell.md`](docs/robotics/factory-cell.md)).

### Demo video

![Six-minute pipeline demo preview](docs/assets/vision/video/pipeline_demo_preview.gif)

[Full 6-minute video](docs/assets/vision/video/pipeline_demo.mp4)

### CPU-only machines

YOLO inference also runs without a GPU (slower, so use a smaller image size):

```bash
INSPECTION_DEVICE=cpu INSPECTION_IMGSZ=640 ./start.sh
```

The YOLO runtime needs `ultralytics` and PyTorch in `Local/.venv`; for a
CPU-only install use the CPU PyTorch wheel to avoid several GB of CUDA
libraries:

```bash
python3 -m venv Local/.venv
Local/.venv/bin/pip install torch --index-url https://download.pytorch.org/whl/cpu
Local/.venv/bin/pip install ultralytics
```

The default OpenCV inspection (`inspection_source:=sim`) needs no PyTorch at
all.

## Robot

| Property | Value |
| --- | --- |
| Model | FANUC CR-7iA/L |
| Type | 6-axis collaborative robot |
| Payload | 7 kg |
| Reach | 911 mm |
| Repeatability | ±0.01 mm (ISO 9283) |
| Mass | 55.000 kg robot + 0.409 kg vacuum end-effector |
| Use in this repo | Simulation only (no hardware integration) |

The description is generated from the real SolidWorks assembly (CAD v3). The DH
dynamics model and the CAD model agree on forward kinematics to **0.0036 mm** at
`q = [30, 20, -40, 10, 50, -15]°` → `[559.46, 335.29, 880.88] mm`.

## Repository layout

```text
.
├── cad/          SolidWorks sources, STEP/STL exports, SW2URDF package
├── docker/       Reproducible ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 image
├── .devcontainer/VS Code / Codespaces development container
├── docs/         Project guide, robotics notes, report, references
├── matlab/       Kinematics, dynamics, trajectories, Simulink and PCB demo
├── ros2_ws/      colcon workspace (description, MoveIt, Gazebo, bringup)
├── scripts/      Helper scripts (URDF checks, launch wrappers)
└── urdf/         DH dynamics model (cr7ial.urdf) used by MATLAB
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

- [Project guide](docs/GUIDE.md)
- [Project overview](docs/project/project-overview.md)
- [System architecture](docs/project/system-architecture.md)
- [Robot description](docs/robotics/robot-description.md)
- [Coordinate frames](docs/robotics/coordinate-frames.md)
- [MoveIt configuration](docs/robotics/moveit-configuration.md)
- [Gazebo simulation](docs/robotics/gazebo-simulation.md)
- [Validation](docs/robotics/validation.md)
- [Course report](docs/coursework/report/README.md)
- [Bibliography](docs/references/bibliography.md)

## License

This project is licensed under the **GNU General Public License v3.0** — see
[`LICENSE`](LICENSE). You are free to use, study, share and modify it; if you
distribute a modified version, it must remain under the GPLv3.

## Acknowledgements

- FANUC for the CR-7iA/L documentation and specifications.
- The ROS 2, MoveIt 2, Gazebo and ros-industrial communities.
