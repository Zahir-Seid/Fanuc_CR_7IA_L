# Reproducible ROS 2 Jazzy environment for the FANUC CR-7iA/L project.
# Includes MoveIt 2 and Gazebo Harmonic (gz-sim) support.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

# Core tooling + simulation + manipulation stack.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        git \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-vcstool \
        ros-jazzy-desktop \
        ros-jazzy-moveit \
        ros-jazzy-ros-gz \
        ros-jazzy-ros-gz-sim \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-xacro \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-joint-state-publisher-gui \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-rviz2 \
        ros-jazzy-controller-manager \
        ros-jazzy-joint-state-broadcaster \
        ros-jazzy-joint-trajectory-controller \
        ros-jazzy-gz-ros2-control \
        liburdfdom-tools \
        libxml2-utils \
    && rm -rf /var/lib/apt/lists/*

# Initialize rosdep (run as root once).
RUN rosdep init 2>/dev/null || true && rosdep update

WORKDIR /workspaces/Fanuc_CR_7IA_L

# Build the workspace when the image is built with the sources present.
COPY ros2_ws /workspaces/Fanuc_CR_7IA_L/ros2_ws
RUN . /opt/ros/jazzy/setup.sh \
    && cd /workspaces/Fanuc_CR_7IA_L/ros2_ws \
    && rosdep install --from-paths src --ignore-src -r -y \
    && colcon build --symlink-install

# Source the workspace automatically in interactive shells.
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
    && echo "[ -f /workspaces/Fanuc_CR_7IA_L/ros2_ws/install/setup.bash ] && source /workspaces/Fanuc_CR_7IA_L/ros2_ws/install/setup.bash" >> /root/.bashrc

CMD ["bash"]
