FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# Locale (recommended by ROS 2 docs)
RUN apt-get update && apt-get install -y locales && \
    locale-gen en_US en_US.UTF-8 && \
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

# Base tools
RUN apt-get update && apt-get install -y \
    curl gnupg2 lsb-release software-properties-common \
    build-essential git

# ROS 2 apt repo (Humble on 22.04)
RUN add-apt-repository universe && \
    mkdir -p /etc/apt/keyrings && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      | gpg --dearmor -o /etc/apt/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
      > /etc/apt/sources.list.d/ros2.list

# Install ROS 2 Humble Desktop + deps from the PDF
RUN apt-get update && apt-get install -y \
    ros-humble-desktop \
    ros-humble-xacro \
    libeigen3-dev \
    libyaml-cpp-dev \
    ros-humble-rviz-visual-tools \
    python3-colcon-common-extensions ros-dev-tools && \
    rm -rf /var/lib/apt/lists/*

# Workspace layout
RUN mkdir -p /ros2_ws/src
WORKDIR /ros2_ws

# Auto-source ROS 2 (and overlay if built)
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> /root/.bashrc

CMD ["/bin/bash"]
