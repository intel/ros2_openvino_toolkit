# ROS 2 OpenVINO Toolkit environment for ROS 2 Lyrical (Ubuntu 26.04) and OpenVINO 2026.5.0
#
# Build from the repository root so that the checked-out sources are used:
#   docker build -f docker/ros2_lyrical/Dockerfile -t ros2_openvino_lyrical .

FROM osrf/ros:lyrical-desktop

# Set non-interactive mode for APT
ENV DEBIAN_FRONTEND=noninteractive

# setting proxy env --option
# If needed, enable the below ENV setting by correct proxies.
# ENV http_proxy=your_proxy
# ENV https_proxy=your_proxy

LABEL maintainer="Jayabalaji Sathiyamoorthi <jayabalaji.sathiyamoorthi@intel.com>"

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Available security updates, build tools, ROS packages and GPU/NPU user-space runtimes
RUN apt-get update && \
    apt-get upgrade -y --no-install-recommends && \
    apt-get install -y --no-install-recommends \
    curl git nano cmake build-essential \
    python3-colcon-common-extensions python3-venv libopencv-dev \
    ros-lyrical-cv-bridge ros-lyrical-yaml-cpp-vendor \
    ros-lyrical-vision-msgs ros-lyrical-rclcpp-lifecycle \
    ros-lyrical-realsense2-camera \
    ros-lyrical-rqt-image-view \
    intel-opencl-icd libze-intel-gpu1 libze1 && \
    rm -rf /var/lib/apt/lists/*

# OpenVINO from the Intel APT repository
COPY script/packaging/setup_openvino_apt.sh /tmp/setup_openvino_apt.sh
RUN /tmp/setup_openvino_apt.sh && \
    apt-get install -y --no-install-recommends openvino-libraries-dev-2026.5.0 && \
    rm -rf /var/lib/apt/lists/* /tmp/setup_openvino_apt.sh

# Ensure non-root user exists and owns the models directory and ROS 2 workspace.
# Mount a host directory to OPENVINO_TOOLKIT_DIR to keep models between runs.
ENV OPENVINO_TOOLKIT_DIR=/opt/openvino_toolkit
RUN (id -u ubuntu >/dev/null 2>&1 || useradd -m -s /bin/bash ubuntu) && \
    mkdir -p ${OPENVINO_TOOLKIT_DIR} /home/ubuntu/ros2_ws/src && \
    chown -R ubuntu:ubuntu ${OPENVINO_TOOLKIT_DIR} /home/ubuntu/ros2_ws

USER ubuntu

# Build ros2 openvino toolkit from the local sources
WORKDIR /home/ubuntu/ros2_ws/src
COPY --chown=ubuntu:ubuntu . /home/ubuntu/ros2_ws/src/ros2_openvino_toolkit

WORKDIR /home/ubuntu/ros2_ws
RUN source /opt/ros/lyrical/setup.bash && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# Source ROS and the workspace in every interactive shell
RUN echo "source /opt/ros/lyrical/setup.bash" >> /home/ubuntu/.bashrc && \
    echo "source /home/ubuntu/ros2_ws/install/setup.bash" >> /home/ubuntu/.bashrc

CMD ["/bin/bash"]
