# ROS 2 setup (Jazzy)

## Option A — Dev container (recommended)

Open the repository in VS Code and choose **Reopen in Container**. The
`.devcontainer/` config builds `docker/Dockerfile`, which contains ROS 2 Jazzy,
MoveIt 2, Gazebo Harmonic and `gz_ros2_control`.

## Option B — Docker

```bash
docker build -t fanuc-cr7ia-l:jazzy -f docker/Dockerfile .
docker run --rm -it --network host \
  -v "$PWD":/workspaces/Fanuc_CR_7IA_L \
  fanuc-cr7ia-l:jazzy
```

## Option C — Native install (Ubuntu 24.04)

```bash
# ROS 2 Jazzy base
sudo apt install ros-jazzy-desktop

# Project dependencies
sudo apt install \
  ros-jazzy-moveit \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-controller-manager \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-gz-ros2-control \
  liburdfdom-tools
```

> Do **not** install `gazebo_ros` — this project uses Gazebo Harmonic via `ros_gz`.

## Build the workspace

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Verify

```bash
ros2 launch fanuc_cr7ia_l_description display.launch.py
```
