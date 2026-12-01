# ROS2 OpenVINO Toolkit Docker Image

This repository contains a Dockerfile for building a Docker image with ROS2 and the OpenVINO toolkit. The image is based on the `osrf/ros:humble-desktop` base image and includes additional tools and libraries for working with OpenVINO and RealSense cameras.

## Features

- ROS2 Humble Desktop
- OpenVINO Toolkit version 2026.5.0
- RealSense ROS camera node (`realsense2_camera`), used with `camera:=realsense`
- User setup with `sudo` privileges
  
## Prerequisites  

- Docker installed on your system
- Network connection & correct proxy settings for downloading base images and dependencies

## Building the Docker Image
  
To build the Docker image, use the following command. The image installs OpenVINO `2026.5.0`.

```bash
docker build -t  ros2_openvino_image  .

```

if you are behind a proxy server use the following command,

```bash
docker build --build-arg  "HTTP_PROXY=http://<your-proxy.com>:<your-port>" -t  ros2_openvino_image  .

```

The image builds the `ros2_humble` branch of `https://github.com/intel/ros2_openvino_toolkit.git`. To build a fork or another branch, set the build arguments `TOOLKIT_REPO` and `TOOLKIT_BRANCH`,

```bash
docker build --build-arg  "TOOLKIT_REPO=https://github.com/<user>/ros2_openvino_toolkit.git" --build-arg  "TOOLKIT_BRANCH=<branch>" -t  ros2_openvino_image  .

```
## Download the Models
Run the setup script inside the container (see [Running the Docker Container](#running-the-docker-container)). It stores the models in `$OPENVINO_TOOLKIT_DIR/models`, or in `~/.local/share/openvino_toolkit/models` when the variable is not set.
It downloads the pre-converted Intel models and converts `ssdlite_mobilenet_v2`, `deeplabv3` and the YOLO26 models (see the [YOLO26 tutorial](../../../doc/quick_start/tutorial_for_yolo26.md)).

```bash
source /home/ubuntu/ros2_ws/install/setup.bash
ros2 run openvino_node setup_models.sh                         # core set of models
ros2 run openvino_node setup_models.sh --sample pipeline_image # models of one sample
ros2 run openvino_node setup_models.sh --all                   # every model that the scripts provide
```

## Running the Docker Container

To run the Docker container, use the following command:

```bash
docker run -it --rm --name  ros2_openvino_container  ros2_openvino_image

```

To run the Docker container with GUI support, use the following command:

```bash
docker run -itd  -e  DISPLAY=$DISPLAY -v  /tmp/.X11-unix:/tmp/.X11-unix  -v  /dev:/dev  --privileged=true  --name  ros2_openvino_container  ros2_openvino_image

```

To keep the downloaded models on the host and to use your own images, mount the corresponding folders (the models folder must be writable for the container user `ubuntu`):

```bash
docker run -itd -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v /dev:/dev -v $HOME/openvino_models:/opt/openvino_toolkit -e OPENVINO_TOOLKIT_DIR=/opt/openvino_toolkit -v /data:/data --privileged=true --name ros2_openvino_container ros2_openvino_image
```

### Explanation of Options

* `-itd`: combines three flags:
  * `-i`: runs the container in interactive mode, keeping the standard input open.
  * `-t`: allocates a pseudo-TTY, which is useful for interactive applications.
  * `-d`: runs the container in detached mode, allowing it to run in the background.
* `-e DISPLAY=$DISPLAY`: sets the DISPLAY environment variable inside the container to match the host's DISPLAY variable. This is necessary for GUI applications to display on the host's screen.
* `-v /tmp/.X11-unix:/tmp/.X11-unix`: mounts the X11 Unix socket from the host to the container. This is required for GUI applications to communicate with the X server on the host.
* `-v /dev:/dev`: mounts the /dev directory from the host to the container, allowing the container to access hardware devices. This is often necessary for applications that interact with hardware, such as cameras or GPUs.
* `-v $HOME/openvino_models:/opt/openvino_toolkit -e OPENVINO_TOOLKIT_DIR=/opt/openvino_toolkit`: mounts a host directory as the models directory of the toolkit, so that the models fetched with setup_models.sh are kept between runs.
* `-v /data:/data`: mounts the /data directory from the host to the container, that contains the images and labels. Replace this with the folder of your images and labels.
* `--privileged=true`: grants the container extended privileges, allowing it to access all devices on the host and perform operations that are typically restricted. This is necessary for certain applications that require direct hardware access.
* `--name ros2_openvino_container`: assigns the name ros2_openvino_container to the running container, making it easier to reference in subsequent Docker commands.
* `ros2_openvino_image`: specifies the name of the Docker image to run. Replace this with the actual name of your built image if it differs.

### GPU and NPU

`-v /dev:/dev --privileged=true` already exposes the Intel GPU (`/dev/dri`) and NPU (`/dev/accel`) of the host. To pass only these devices, replace both options with `--device /dev/dri --device /dev/accel --group-add $(stat -c %g /dev/dri/renderD128)`; the group is needed because the image runs as the non-root user `ubuntu`.

The image does not contain the user-space drivers of these devices. Install them inside the container:

* GPU: `sudo apt install intel-opencl-icd`, or a newer driver as described in the [OpenVINO GPU configuration](https://docs.openvino.ai/2026/get-started/install-openvino/configurations/configurations-intel-gpu.html).
* NPU: the [Intel NPU driver](https://github.com/intel/linux-npu-driver).

Then select the device at launch, for example `ros2 launch openvino_node pipeline_image.launch.py device:=GPU`. The device in use is printed at startup.

### Notes

* Ensure that your host's X11 server is configured to allow connections from the Docker container. You may need to run xhost +local:docker on the host to permit this.

* The --privileged flag provides the container with elevated permissions, which can pose security risks. Use it only when necessary and understand the implications.
