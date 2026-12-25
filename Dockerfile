FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# Install Gazebo Harmonic bridge, SLAM, Nav2, TF/graph tools, and Python deps
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-xacro \
    ros-jazzy-tf2-tools \
    ros-jazzy-rqt-graph \
    ros-jazzy-turtlebot3-description \
    ros-jazzy-teleop-twist-keyboard \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-scipy \
    python3-yaml \
    mesa-utils \
    libgl1 \
    libglx-mesa0 \
    && rm -rf /var/lib/apt/lists/*

# Workspace setup
WORKDIR /ros2_ws

# Auto-source ROS 2 and the workspace in interactive shells
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
    && echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> /root/.bashrc

CMD ["bash"]