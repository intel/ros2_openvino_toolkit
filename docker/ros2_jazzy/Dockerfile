# ROS 2 OpenVINO Toolkit Environment (master f1b1ca4d914186a1881b87f103be9c6e910c9d80)

FROM osrf/ros:jazzy-desktop

# Set non-interactive mode for APT
ENV DEBIAN_FRONTEND=noninteractive

# setting proxy env --option 
# If needed, enable the below ENV setting by correct proxies.
# ENV http_proxy=your_proxy
# ENV https_proxy=your_proxy

# Maintainer information
LABEL maintainer="Jayabalaji Sathiyamoorthi <jayabalaji.sathiyamoorthi@intel.com>"

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Install the available security updates, dependencies, OpenVINO, and the RealSense ROS camera node
RUN apt-get update && \
    apt-get upgrade -y --no-install-recommends && \
    apt-get install -y --no-install-recommends \
    curl wget gnupg2 lsb-release nano software-properties-common \
    apt-transport-https libyaml-cpp-dev ros-jazzy-libyaml-vendor ros-jazzy-cv-bridge \
    ros-jazzy-vision-msgs ros-jazzy-rclcpp-lifecycle \
    ros-jazzy-realsense2-camera python3-venv \
    libgtk-3-dev git cmake build-essential nano && \
    # Add OpenVINO GPG key and repository
    wget -qO- https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | gpg --dearmor -o /etc/apt/trusted.gpg.d/intel.gpg && \
    echo "deb https://apt.repos.intel.com/openvino ubuntu24 main" | tee /etc/apt/sources.list.d/intel-openvino.list && \
    apt-get update && \
    apt-get install -y --no-install-recommends openvino-2026.5.0 && \
    rm -rf /var/lib/apt/lists/*

# Ensure non-root user exists
RUN id -u ubuntu >/dev/null 2>&1 || useradd -m -s /bin/bash ubuntu

USER ubuntu

# build ros2 openvino toolkit
# Repository and branch of the toolkit; override with --build-arg to build a fork or another branch.
ARG TOOLKIT_REPO=https://github.com/intel/ros2_openvino_toolkit.git
ARG TOOLKIT_BRANCH=ros2_jazzy
WORKDIR /home/ubuntu
RUN mkdir -p ros2_ws/src
WORKDIR /home/ubuntu/ros2_ws/src
RUN git clone -b "${TOOLKIT_BRANCH}" "${TOOLKIT_REPO}" ros2_openvino_toolkit
WORKDIR /home/ubuntu/ros2_ws
RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
