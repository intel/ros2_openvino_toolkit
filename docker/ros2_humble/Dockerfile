# ros2 openvino toolkit env master f1b1ca4d914186a1881b87f103be9c6e910c9d80

FROM osrf/ros:humble-desktop

# Set non-interactive mode for APT
ENV DEBIAN_FRONTEND=noninteractive

# setting proxy env --option 
# If needed, enable the below ENV setting by correct proxies.
# ENV http_proxy=your_proxy
# ENV https_proxy=your_proxy

# maintainer information
LABEL maintainer="Jayabalaji Sathiyamoorthi <jayabalaji.sathiyamoorthi@intel.com>"

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# install the available security updates, OpenVINO and dependencies
# https://docs.openvino.ai/2026/get-started/install-openvino/install-openvino-apt.html
RUN apt-get update && \
    apt-get upgrade -y --no-install-recommends && \
    apt-get install -y --no-install-recommends wget curl gnupg2 lsb-release software-properties-common apt-transport-https nano python3.11-venv && \
    wget -qO- https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | gpg --dearmor -o /etc/apt/trusted.gpg.d/intel.gpg && \
    echo "deb https://apt.repos.intel.com/openvino ubuntu22 main" > /etc/apt/sources.list.d/intel-openvino.list && \
    apt-get update && \
    apt-get install -y --no-install-recommends openvino-2026.5.0 && \
    rm -rf /var/lib/apt/lists/*

# RealSense ROS camera node and ROS 2 build dependencies
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
    ros-humble-realsense2-camera \
    ros-humble-vision-msgs \
    ros-humble-rclcpp-lifecycle \
    libgflags-dev \
    && rm -rf /var/lib/apt/lists/*

#Install sudo and setup ubuntu user and password to "ubuntu"
RUN apt-get update && apt-get install -y --no-install-recommends sudo && \
    echo "root:ubuntu" | chpasswd && \
    useradd -m -s /bin/bash ubuntu && \
    echo "ubuntu:ubuntu" | chpasswd && \
    usermod -aG sudo ubuntu && \
    rm -rf /var/lib/apt/lists/*

# Set working directory and Switch to user "ubuntu"
WORKDIR /home/ubuntu
USER ubuntu

# build ros2 openvino toolkit
# Repository and branch of the toolkit; override with --build-arg to build a fork or another branch.
ARG TOOLKIT_REPO=https://github.com/intel/ros2_openvino_toolkit.git
ARG TOOLKIT_BRANCH=ros2_humble
RUN mkdir -p ros2_ws/src
WORKDIR /home/ubuntu/ros2_ws/src
RUN git clone -b "${TOOLKIT_BRANCH}" "${TOOLKIT_REPO}" ros2_openvino_toolkit && \
    git clone -b humble https://github.com/ros-perception/vision_opencv.git
WORKDIR /home/ubuntu/ros2_ws
RUN source /opt/ros/humble/setup.bash \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
