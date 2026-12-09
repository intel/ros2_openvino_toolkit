<div align="center">

# ros2_openvino_toolkit

**Deep learning inference for ROS 2 with Intel® OpenVINO™ on Intel CPU, GPU and NPU**

[![OpenVINO](https://img.shields.io/badge/OpenVINO-2026.5.0-6E2C91)](https://docs.openvino.ai/2026/)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Lyrical-22314E?logo=ros&logoColor=white)](#ros2-version-supported)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20%7C%2024.04%20%7C%2026.04-E95420?logo=ubuntu&logoColor=white)](#prerequisite)
[![License](https://img.shields.io/github/license/intel/ros2_openvino_toolkit)](./LICENSE)

<img src="./data/images/readme/hero.svg" width="100%" alt="ROS 2 OpenVINO Toolkit: camera inputs, a YAML pipeline and OpenVINO on Intel CPU, GPU or NPU, published as ROS 2 topics">

**[Quick Start](#quick-start)** &nbsp;&middot;&nbsp;
**[Supported Features](#inference-features-supported)** &nbsp;&middot;&nbsp;
**[YOLO26](./doc/quick_start/tutorial_for_yolo26.md)** &nbsp;&middot;&nbsp;
**[OCR](./doc/quick_start/tutorial_for_ocr.md)** &nbsp;&middot;&nbsp;
**[Developer Guide](./doc/developer_guide.md)** &nbsp;&middot;&nbsp;
**[Debian Packages](#install-from-debian-packages)** &nbsp;&middot;&nbsp;
**[Docker](#deploy-in-docker)** &nbsp;&middot;&nbsp;
**[Releases](https://github.com/intel/ros2_openvino_toolkit/releases)**

</div>

## Table of Contents
* [➤ Overview](#overview)
  * [ROS2 Version Supported](#ros2-version-supported)
  * [Inference Features Supported](#inference-features-supported)
* [➤ Prerequisite](#prerequisite)
* [➤ Introduction](#introduction)
  * [Design Architecture](#design-architecture)
  * [Logic Flow](#logic-flow)
* [➤ Supported Features](#supported-features)
  * [Multiple Input Components](#multiple-input-components)
  * [Inference Implementations](#inference-implementations)
  * [ROS Interfaces and Outputs](#ros-interfaces-and-outputs)
  * [Demo Result Snapshots](#demo-result-snapshots)
* [➤ Installation & Launching](#installation-and-launching)
  * [Deploy in Local Environment](#deploy-in-local-environment)
  * [Deploy in Docker](#deploy-in-docker)
  * [Install from Debian Packages](#install-from-debian-packages)
  * [Test in a Container](#test-in-a-container)
* [➤ Reference](#reference)
* [➤ FAQ](#faq)
* [➤ Feedback](#feedback)
* [➤ More Information](#more-information)

## Overview

<p align="center">
  <img src="./data/images/readme/at_a_glance.svg" width="100%" alt="At a glance: supported perception tasks, why on-device inference matters at the edge, and how the toolkit is packaged and tested">
</p>

### ROS2 Version Supported

|Branch|ROS 2|Ubuntu|OpenVINO|Build|Package|Format|Release|
|---|---|:---:|:---:|:---:|:---:|:---:|:---:|
|[main](https://github.com/intel/ros2_openvino_toolkit/tree/main)|Jazzy (development branch)|24.04|2026.5.0|-|-|-|-|
|[ros2_lyrical](https://github.com/intel/ros2_openvino_toolkit/tree/ros2_lyrical)|Lyrical (pre-release)|26.04|2026.5.0|[![Build][lyrical-build-badge]][lyrical-build]|[![Debian package][lyrical-deb-badge]][lyrical-deb]|[![Code format][lyrical-format-badge]][lyrical-format]|[![Release][lyrical-release-badge]][releases]|
|[ros2_jazzy](https://github.com/intel/ros2_openvino_toolkit/tree/ros2_jazzy)|Jazzy|24.04|2026.5.0|[![Build][jazzy-build-badge]][jazzy-build]|[![Debian package][jazzy-deb-badge]][jazzy-deb]|[![Code format][jazzy-format-badge]][jazzy-format]|[![Release][jazzy-release-badge]][releases]|
|[ros2_humble](https://github.com/intel/ros2_openvino_toolkit/tree/ros2_humble)|Humble|22.04|2026.5.0|[![Build][humble-build-badge]][humble-build]|[![Debian package][humble-deb-badge]][humble-deb]|[![Code format][humble-format-badge]][humble-format]|[![Release][humble-release-badge]][releases]|

[humble-build-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/ubuntu-22.04-humble.yml?branch=ros2_humble&label=build
[humble-build]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/ubuntu-22.04-humble.yml?query=branch%3Aros2_humble
[humble-deb-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/debian-package.yml?branch=ros2_humble&label=deb
[humble-deb]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/debian-package.yml?query=branch%3Aros2_humble
[humble-format-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/code_format.yml?branch=ros2_humble&label=format
[humble-format]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/code_format.yml?query=branch%3Aros2_humble
[humble-release-badge]: https://img.shields.io/github/v/release/intel/ros2_openvino_toolkit?filter=humble%2F*&display_name=tag&label=release
[jazzy-build-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/ubuntu-24.04-jazzy.yml?branch=ros2_jazzy&label=build
[jazzy-build]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/ubuntu-24.04-jazzy.yml?query=branch%3Aros2_jazzy
[jazzy-deb-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/debian-package.yml?branch=ros2_jazzy&label=deb
[jazzy-deb]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/debian-package.yml?query=branch%3Aros2_jazzy
[jazzy-format-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/code_format.yml?branch=ros2_jazzy&label=format
[jazzy-format]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/code_format.yml?query=branch%3Aros2_jazzy
[jazzy-release-badge]: https://img.shields.io/github/v/release/intel/ros2_openvino_toolkit?filter=jazzy%2F*&display_name=tag&label=release
[lyrical-build-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/ubuntu-26.04-lyrical.yml?branch=ros2_lyrical&label=build
[lyrical-build]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/ubuntu-26.04-lyrical.yml?query=branch%3Aros2_lyrical
[lyrical-deb-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/debian-package.yml?branch=ros2_lyrical&label=deb
[lyrical-deb]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/debian-package.yml?query=branch%3Aros2_lyrical
[lyrical-format-badge]: https://img.shields.io/github/actions/workflow/status/intel/ros2_openvino_toolkit/code_format.yml?branch=ros2_lyrical&label=format
[lyrical-format]: https://github.com/intel/ros2_openvino_toolkit/actions/workflows/code_format.yml?query=branch%3Aros2_lyrical
[lyrical-release-badge]: https://img.shields.io/github/v/release/intel/ros2_openvino_toolkit?filter=lyrical%2F*&display_name=tag&label=release
[releases]: https://github.com/intel/ros2_openvino_toolkit/releases

OpenVINO is installed from the [Intel APT repository](https://docs.openvino.ai/2026/get-started/install-openvino/install-openvino-apt.html) on all branches. `main` is the development branch and tracks the Jazzy line. `ros2_jazzy`, `ros2_humble` and `ros2_lyrical` are the maintenance branches of each ROS 2 distribution, and each release is tagged as `<distro>/<version>`, for example `humble/2026.5.0`. Releases for end-of-life distributions (Dashing, Eloquent, Foxy, Galactic) are kept as `archive/*` tags.

The version of a release is the OpenVINO release that the packages are built against. A release that keeps the OpenVINO release raises the Debian revision (`2026.5.0-2`).

### Inference Features Supported
* [x] Object Detection
* [x] Face Detection
* [x] Age Gender Recognition
* [x] Emotion Recognition
* [x] Head Pose Estimation
* [x] Object Segmentation (Semantic & Instance)
* [x] Keypoint Detection (Pose Estimation)
* [x] Oriented Object Detection (OBB)
* [x] Image Classification
* [x] Depth Estimation
* [x] Person Re-Identification
* [x] Vehicle Attribute Detection
* [x] Vehicle License Plate Detection
* [x] Text Detection and Recognition (OCR)
* [x] **Intel NPU (Neural Processing Unit) Support** - Hardware acceleration for Intel Core Ultra processors

## Prerequisite

|Prerequisite|Mandatory?|Description|
|-----------------------|-----------------------|--------------------------------|
|**Processor**|Mandatory|A platform with Intel processors assembled. (Refer to the [OpenVINO system requirements](https://docs.openvino.ai/2026/about-openvino/release-notes-openvino/system-requirements.html) for the full list of Intel processors supported.)|
|**OS**|Mandatory|Only Ubuntu is tested. Use the Ubuntu release that matches your ROS 2 distribution. **For example: Ubuntu 22.04 for Humble, Ubuntu 24.04 for Jazzy, Ubuntu 26.04 for Lyrical.**|
|**ROS2**|Mandatory|Choose the distribution matching your OS and check out the corresponding branch from the table in section [**ROS2 Version Supported**](#ros2-version-supported).|
|**OpenVINO**|Mandatory|The version of OpenVINO toolkit is decided by the OS and ROS2 distros you use. See the table above in Section [**ROS2 Version Supported**](#ros2-version-supported).|
|**RealSense Camera**|Optional|RealSense Camera is optional, you may choose these alternatives as the input: Standard Camera, ROS Image Topic, Video/Image File or RTSP camera.|

## Introduction
### Design Architecture
<p><details><summary>Architecture Design</summary>
From the view of hierarchical architecture design, the package is divided into different functional components, as shown in the picture below.

![OpenVINO_Architecture](./doc/design/arch_design-hierarchical_components.svg "OpenVINO RunTime Architecture")

<p>
<details>
<summary>Intel® OpenVINO™ toolkit</summary>

- **Intel® OpenVINO™ toolkit** provides a ROS-adapted runtime framework of neural network which quickly deploys applications and solutions for vision inference. By leveraging Intel® OpenVINO™ toolkit and corresponding libraries, this ROS2 runtime framework extends workloads across Intel® hardware and maximizes performance.
  - Runs the same model on the Intel CPU, the integrated or discrete (Arc) GPU and the NPU of Intel Core Ultra processors through a common API.
  - The `AUTO` and `HETERO` virtual devices select a device or split a model between devices, e.g. `AUTO` or `HETERO:GPU,CPU` (`HETERO` needs its device list).
  - Pre- and post-processing use OpenCV\*.
See the [OpenVINO repository](https://github.com/openvinotoolkit/openvino) for an introduction to Intel OpenVINO™.
</details>
</p>

<p>
<details>
<summary>ROS OpenVINO Runtime Framework</summary>

- **ROS OpenVINO Runtime Framework** is the main body of this repo. It provides pipeline lifecycle management, a shared `ov::Core` managed by `EngineManager` (with device probing/reporting and `ov::AnyMap` runtime property configuration such as `cache_dir` and `performance_mode`), and ROS 2 adapters. See the [Developer Guide](./doc/developer_guide.md) for C++ integration, CMake target usage, and adding new models.
</details>
</p>

<p>
<details>
<summary>ROS Input & Output</summary>

- **Diverse Input resources** are data resources to be inferred and analyzed with the OpenVINO framework.
- **ROS interfaces and outputs** currently include _Topic_ and _service_. Natively, RViz output and CV image window output are also supported by refactoring topic message and inference results.
</details>
</p>

<p>
<details>
<summary>Optimized Models</summary>

- **Optimized Models** are models in the OpenVINO intermediate representation (IR). The model conversion tools of Intel® OpenVINO™ toolkit import trained models from frameworks such as PyTorch, TensorFlow, ONNX and PaddlePaddle and convert them to this unified format.
  The toolkit can also compress the weights to FP16 and quantize a model to INT8.
</details>
</p>
</details></p>

### Logic Flow
<p><details><summary> Logic Flow</summary>
From the view of logic implementation, the package introduces the definitions of parameter manager, pipeline and pipeline manager. The following picture depicts how these entities co-work together when the corresponding program is launched.

![Logic_Flow](./data/images/implementation_logic.PNG "OpenVINO RunTime Logic Flow")

Once a corresponding program is launched with a specified .yaml config file passed in the .launch file or via command line, _**parameter manager**_ analyzes the configurations about pipeline and the whole framework, then shares the parsed configuration information with pipeline procedure.
A _**pipeline instance**_ is created by following the configuration info and is added into _**pipeline manager**_ for lifecycle control and inference action triggering.

The contents in **.yaml config file** should be well structured and follow the supported rules and entity names. Please see [yaml configuration guidance](./doc/quick_start/yaml_configuration_guide.md) for how to create or edit the config files.

<p>
<details>
<summary>Pipeline</summary>

**Pipeline** fulfills the whole data handling process: initializing Input Component for image data gathering and formatting; building up the structured inference network and passing the formatted data through the inference network; transferring the inference results and handling output, etc.
</details>
</p>

<p>
<details>
<summary>Pipeline manager</summary>

**Pipeline manager** manages all the created pipelines according to the inference requests or external demands (say, system exception, resource limitation, or end user's operation). Because of co-working with resource management and being aware of the whole framework, it covers the ability of performance optimization by sharing system resource between pipelines and reducing the burden of data copy.
</details>
</p>
</details></p>

## Supported Features
### Multiple Input Components
Currently, the package supports several input resources for acquiring image data. The following tables are listed:

<p>
<details>
<summary>Input Resource Table</summary>

|Input Resource|Description|
|--------------------|------------------------------------------------------------------|
|StandardCamera|Any RGB camera with USB port supporting. Currently only the first USB camera if many are connected.|
|RealSenseCamera| Deprecated alias of `RealSenseCameraTopic`: reads the image topic of the RealSense ROS node (`camera:=realsense`). The toolkit no longer links librealsense, so it works with any librealsense version.|
|ImageTopic| Any ROS topic which is structured in image message.|
|Image| Any image file which can be parsed by openCV, such as .png, .jpeg.|
|Video| Any video file which can be parsed by openCV.|
|IpCamera| Any RTSP server which can push video stream.|

</details>
</p>

### Inference Implementations
Currently, the corresponding relation of supported inference features, models used and yaml configurations are listed as follows:

<p>
<details>
<summary>Inference Feature Correspondence Table</summary>

|Inference|Description|YAML Configuration|Model Used|
|-----------------------|------------------------------------------------------------------|----------------------|----------------------|
|Face Detection| Object Detection task applied to face recognition using a sequence of neural networks.|[pipeline_image.yaml](./sample/param/pipeline_image.yaml)<br>[pipeline_image_video.yaml](./sample/param/pipeline_image_video.yaml)<br>[pipeline_people.yaml](./sample/param/pipeline_people.yaml)<br>[pipeline_people_ip.yaml](./sample/param/pipeline_people_ip.yaml)|[face-detection-adas-0001](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/face-detection-adas-0001)<br>[age-gender-recognition-retail-0013](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/age-gender-recognition-retail-0013)<br>[emotions-recognition-retail-0003](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/emotions-recognition-retail-0003)<br>[head-pose-estimation-adas-0001](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/head-pose-estimation-adas-0001)|
|Emotion Recognition| Emotion recognition based on detected face image.|[pipeline_image.yaml](./sample/param/pipeline_image.yaml)<br>[pipeline_image_video.yaml](./sample/param/pipeline_image_video.yaml)<br>[pipeline_people.yaml](./sample/param/pipeline_people.yaml)<br>[pipeline_people_ip.yaml](./sample/param/pipeline_people_ip.yaml)|[emotions-recognition-retail-0003](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/emotions-recognition-retail-0003)|
|Age & Gender Recognition| Age and gender recognition based on detected face image.|[pipeline_image.yaml](./sample/param/pipeline_image.yaml)<br>[pipeline_image_video.yaml](./sample/param/pipeline_image_video.yaml)<br>[pipeline_people.yaml](./sample/param/pipeline_people.yaml)<br>[pipeline_people_ip.yaml](./sample/param/pipeline_people_ip.yaml)|[age-gender-recognition-retail-0013](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/age-gender-recognition-retail-0013)|
|Head Pose Estimation| Head pose estimation based on detected face image.|[pipeline_image.yaml](./sample/param/pipeline_image.yaml)<br>[pipeline_image_video.yaml](./sample/param/pipeline_image_video.yaml)<br>[pipeline_people.yaml](./sample/param/pipeline_people.yaml)<br>[pipeline_people_ip.yaml](./sample/param/pipeline_people_ip.yaml)|[head-pose-estimation-adas-0001](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/head-pose-estimation-adas-0001)|
|Object Detection| Object detection based on SSD-based or YOLO26 trained models.|[pipeline_object.yaml](./sample/param/pipeline_object.yaml)<br>[pipeline_object_topic.yaml](./sample/param/pipeline_object_topic.yaml)<br>[pipeline_yolo26_detection.yaml](./sample/param/pipeline_yolo26_detection.yaml)|[ssdlite_mobilenet_v2](./doc/quick_start/getting_started_with_ros2_ov2.0.md#4-download-the-models)<br>[yolo26](./doc/quick_start/tutorial_for_yolo26.md)|
|Vehicle and License Detection| Vehicle and license detection based on Intel models.|[pipeline_vehicle_detection.yaml](./sample/param/pipeline_vehicle_detection.yaml)|[vehicle-license-plate-detection-barrier-0106](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/vehicle-license-plate-detection-barrier-0106)<br>[vehicle-attributes-recognition-barrier-0039](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/vehicle-attributes-recognition-barrier-0039)<br>[license-plate-recognition-barrier-0001](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/license-plate-recognition-barrier-0001)|
|Object Segmentation - Semantic| semantic segmentation, assign a class label to each pixel in an image. |[pipeline_segmentation.yaml](./sample/param/pipeline_segmentation.yaml)<br>[pipeline_segmentation_image.yaml](./sample/param/pipeline_segmentation_image.yaml)<br>[pipeline_video.yaml](./sample/param/pipeline_video.yaml)<br>[pipeline_yolo26_semantic.yaml](./sample/param/pipeline_yolo26_semantic.yaml)|[semantic-segmentation-adas-0001](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/semantic-segmentation-adas-0001)<br>[deeplabv3](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/public/deeplabv3)<br>[yolo26-sem](./doc/quick_start/tutorial_for_yolo26.md)|
| Object Segmentation - Instance | Instance Segmentation, combination of semantic segmentation & object detection. | [pipeline_yolo26_segmentation.yaml](./sample/param/pipeline_yolo26_segmentation.yaml) | [yolo26-seg](./doc/quick_start/tutorial_for_yolo26.md)|
|Keypoint Detection| Detection of persons and their body keypoints (pose estimation).|[pipeline_yolo26_pose.yaml](./sample/param/pipeline_yolo26_pose.yaml)|[yolo26-pose](./doc/quick_start/tutorial_for_yolo26.md)|
|Oriented Object Detection| Object detection with rotated bounding boxes (OBB).|[pipeline_yolo26_obb.yaml](./sample/param/pipeline_yolo26_obb.yaml)|[yolo26-obb](./doc/quick_start/tutorial_for_yolo26.md)|
|Image Classification| Classification of the whole image.|[pipeline_yolo26_classification.yaml](./sample/param/pipeline_yolo26_classification.yaml)|[yolo26-cls](./doc/quick_start/tutorial_for_yolo26.md)|
|Depth Estimation| Estimation of the depth of each pixel of an image.|[pipeline_yolo26_depth.yaml](./sample/param/pipeline_yolo26_depth.yaml)|[yolo26-depth](./doc/quick_start/tutorial_for_yolo26.md)|
|Person Attributes| Person attributes based on object detection.|[pipeline_person_attributes.yaml](./sample/param/pipeline_person_attributes.yaml)|[person-attributes-recognition-crossroad-0230](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/person-attributes-recognition-crossroad-0230)<br>[person-detection-retail-0013](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/person-detection-retail-0013)|
|Text Recognition (OCR)| Detection and recognition of the text lines in the frame or in detected objects.|[pipeline_ocr.yaml](./sample/param/pipeline_ocr.yaml)<br>[pipeline_ocr_roi.yaml](./sample/param/pipeline_ocr_roi.yaml)<br>[image_text_server.yaml](./sample/param/image_text_server.yaml)|[PP-OCRv6](./doc/quick_start/tutorial_for_ocr.md)|
|Person Reidentification|Person reidentification based on object detection.|[pipeline_reidentification.yaml](./sample/param/pipeline_reidentification.yaml)|[person-detection-retail-0013](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/person-detection-retail-0013)<br>[person-reidentification-retail-0277](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3/models/intel/person-reidentification-retail-0277)|

</details>
</p>

### ROS interfaces and outputs
The inference results can be output in several types. One or more types can be enabled for any inference pipeline.
#### Topic
Specific topic(s) can be generated and published according to the given inference functionalities. Publishers are created lazily so only topics produced by active inferences are advertised. In addition to `object_msgs` (`RosTopic`), standard ROS 2 `vision_msgs` output (`VisionMsgsTopic`) is supported for `Detection2DArray` (`vision_detections`, `vision_faces`, `vision_oriented_detections`) and `Classification` (`vision_classification`).

<p>
<details>
<summary>Published Topic Correspondence Table</summary>

|Inference|Published Topic|
|---|---|
|People Detection|```/ros2_openvino_toolkit/face_detection```([object_msgs:msg:ObjectsInBoxes](./object_msgs/msg/ObjectsInBoxes.msg))|
|Emotion Recognition|```/ros2_openvino_toolkit/emotions_recognition```([object_msgs:msg:EmotionsStamped](./object_msgs/msg/EmotionsStamped.msg))|
|Age and Gender Recognition|```/ros2_openvino_toolkit/age_genders_Recognition```([object_msgs:msg:AgeGenderStamped](./object_msgs/msg/AgeGenderStamped.msg))|
|Head Pose Estimation|```/ros2_openvino_toolkit/headposes_estimation```([object_msgs:msg:HeadPoseStamped](./object_msgs/msg/HeadPoseStamped.msg))|
|Object Detection|```/ros2_openvino_toolkit/detected_objects```([object_msgs::msg::ObjectsInBoxes](./object_msgs/msg/ObjectsInBoxes.msg))|
|Object Segmentation|```/ros2_openvino_toolkit/segmented_objects```([object_msgs::msg::ObjectsInMasks](./object_msgs/msg/ObjectsInMasks.msg))|
|Keypoint Detection|```/ros2_openvino_toolkit/detected_keypoints```([object_msgs::msg::ObjectsWithKeypoints](./object_msgs/msg/ObjectsWithKeypoints.msg))|
|Oriented Object Detection|```/ros2_openvino_toolkit/detected_oriented_objects```([object_msgs::msg::ObjectsInOrientedBoxes](./object_msgs/msg/ObjectsInOrientedBoxes.msg))|
|Image Classification|```/ros2_openvino_toolkit/classified_objects```([object_msgs::msg::Objects](./object_msgs/msg/Objects.msg))|
|Depth Estimation|```/ros2_openvino_toolkit/depth_image```([sensor_msgs::msg::Image](https://docs.ros.org/en/api/sensor_msgs/html/msg/Image.html))|
|Person Reidentification|```/ros2_openvino_toolkit/reidentified_persons```([object_msgs::msg::ReidentificationStamped](./object_msgs/msg/ReidentificationStamped.msg))|
|Vehicle Detection|```/ros2_openvino_toolkit/detected_vehicles_attribs```([object_msgs::msg::VehicleAttribsStamped](./object_msgs/msg/VehicleAttribsStamped.msg))|
|Vehicle License Detection|```/ros2_openvino_toolkit/detected_license_plates```([object_msgs::msg::LicensePlateStamped](./object_msgs/msg/LicensePlateStamped.msg))|
|Text Recognition (OCR)|```/ros2_openvino_toolkit/recognized_texts```([object_msgs::msg::TextsStamped](./object_msgs/msg/TextsStamped.msg))|

</details>
</p>

#### Service
Several ROS2 Services are created, expecting to be used in client/server mode, especially when synchronously getting inference results for a given image frame or when managing inference pipeline's lifecycle.</br>

<p>
<details>
<summary>Service Correspondence Table</summary>

|Inference|Service|
|---|---|
|Object Detection Service|```/detect_object```([object_msgs::srv::DetectObject](./object_msgs/srv/DetectObject.srv))|
|Face Detection Service|```/detect_face```([object_msgs::srv::DetectObject](./object_msgs/srv/DetectObject.srv))|
|Age Gender Detection Service|```/detect_age_gender```([object_msgs::srv::AgeGender](./object_msgs/srv/AgeGenderSrv.srv))|
|Headpose Detection Service|```/detect_head_pose```([object_msgs::srv::HeadPose](./object_msgs/srv/HeadPoseSrv.srv))|
|Emotion Detection Service|```/detect_emotion```([object_msgs::srv::Emotion](./object_msgs/srv/EmotionSrv.srv))|
|Text Recognition Service (`image_text_server.launch.py`)|```/openvino_toolkit/service```([object_msgs::srv::RecognizeText](./object_msgs/srv/RecognizeText.srv))|

</details>
</p>

#### Composable Lifecycle Node
`openvino_node` also provides `ComposablePipeline`, a `rclcpp_lifecycle::LifecycleNode` registered with `rclcpp_components` that accepts standard ROS 2 parameters (`config_path`, `device`, `cache_dir`, `camera_topic`, `headless`) and maps lifecycle transitions (`configure` → load/compile, `activate` → run, `deactivate` → stop, `cleanup` → release). See the [Developer Guide](./doc/developer_guide.md) for usage examples.

#### RViz
RViz display is also supported by the composited topic of original image frame with inference result.
To show in RViz tool, add an image marker with the composited topic:
```/ros2_openvino_toolkit/image_rviz```([sensor_msgs::Image](https://docs.ros.org/en/api/sensor_msgs/html/msg/Image.html))

#### Image Window
OpenCV based image window is natively supported by the package.
To enable window, Image Window output should be added into the output choices in .yaml config file. Refer to [the config file guidance](./doc/quick_start/yaml_configuration_guide.md) for more information about checking/adding this feature in your launching.

### Demo Result Snapshots
<p><details><summary>Demo Snapshots</summary>
For the snapshot of demo results, refer to the following picture.

* Face detection input from standard camera
![face_detection_demo_image](./data/images/face_detection.png "face detection demo image")

* Object detection input from realsense camera
![object_detection_demo_realsense](./data/images/object_detection.gif "object detection demo realsense")

* Object segmentation input from video
![object_segmentation_demo_video](./data/images/object_segmentation.gif "object segmentation demo video")

* Person reidentification input from standard camera
![person_reidentification_demo_video](./data/images/person-reidentification.gif "person reidentification demo video")
</details></p>

## Installation and Launching

### Quick Start
Commands below are for the `ros2_jazzy` branch (Ubuntu 24.04). The full walkthrough, including prerequisites and troubleshooting, is in the [getting started guide](./doc/quick_start/getting_started_with_ros2_ov2.0.md).

```bash
# 1. Get the sources, install OpenVINO from the Intel APT repository and the Python venv module for the model scripts
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/intel/ros2_openvino_toolkit -b ros2_jazzy
sudo ./ros2_openvino_toolkit/script/packaging/setup_openvino_apt.sh
sudo apt install openvino-libraries-dev-2026.5.0 python3-venv

# 2. Build
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 3. Get the models and run a demo on a sample image
ros2 run openvino_node setup_models.sh
ros2 launch openvino_node pipeline_image.launch.py
```

#### Get the models
One command fetches the models: it downloads the pre-converted Intel models and converts or exports the others on your machine. Models that are already present are skipped, so it is safe to run again.

|Command|Result|
|---|---|
|`ros2 run openvino_node setup_models.sh`|Core set: all pre-converted Intel models, SSD object detection, DeepLabv3 segmentation, YOLO26 detection, PP-OCRv6 small text recognition|
|`ros2 run openvino_node setup_models.sh --sample pipeline_segmentation`|Only the models of one sample (launch file or YAML name)|
|`ros2 run openvino_node setup_models.sh --all`|Every model that the scripts provide, including all YOLO26 tasks|
|`ros2 run openvino_node setup_models.sh --list`|The models of all samples and whether they are present|

A launch file that misses a model prints the command that fetches it. Add `fetch_models:=true` to fetch the missing models before the launch starts:

```bash
ros2 launch openvino_node pipeline_segmentation.launch.py fetch_models:=true
```

The first conversion or export creates a Python environment, which takes a few minutes (about 2 GB for YOLO26). The individual scripts `download_models.sh`, `export_yolo26.sh`, `export_ssdlite_mobilenet_v2.sh`, `export_deeplabv3.sh` and `export_ppocr.sh` remain available for finer control, see `--help` of each script.

#### Choose the inference device
Every sample launch file accepts a `device` argument that overrides the `engine:` value of all models in the YAML file. Without it, the YAML values are used.

```bash
ros2 launch openvino_node pipeline_image.launch.py device:=GPU   # CPU, GPU, NPU, AUTO, ...
```

The device each model actually runs on is printed at startup (`Engine created: requested device=GPU, executing on=GPU.0`) and drawn on the output image next to the FPS (`FPS` is only shown for camera and video inputs). `NPU` is available on Intel Core Ultra processors.

With `device:=NPU`, models with a TopK post-processing (the end-to-end YOLO26 models and the semantic segmentation models) run TopK and the operations after it on the CPU, because the NPU compiler cannot compile them; the device is then reported as `NPU,CPU`.

#### Where models and data are located

|What|Location|
|---|---|
|Models|`$OPENVINO_TOOLKIT_DIR/models`, else `~/.local/share/openvino_toolkit/models`, else `/opt/openvino_toolkit/models`|
|Labels and sample images|Installed with the package (`share/openvino_node/data`)|

The YAML files use the placeholders `<OPENVINO_NODE_SHARE>` (the models location above) and `<OPENVINO_DATA>` (labels and images). The launch files resolve them at start-up with [launch_helpers.py](./sample/launch/launch_helpers.py), so no path needs to be edited.

#### YOLO26 pipelines
[Ultralytics YOLO26](https://docs.ultralytics.com/models/yolo26/) models run in pipelines for object detection, instance segmentation, keypoint detection, oriented bounding boxes, classification, semantic segmentation and depth estimation.
The models are exported on your machine by a script, which needs about 2 GB for a Python environment. They are licensed by Ultralytics under AGPL-3.0 and are not part of this repository.

```bash
ros2 run openvino_node setup_models.sh --sample pipeline_yolo26_detection --sample pipeline_yolo26_pose
ros2 launch openvino_node pipeline_yolo26_detection.launch.py
ros2 launch openvino_node pipeline_yolo26_pose.launch.py device:=GPU
```

See the [YOLO26 tutorial](./doc/quick_start/tutorial_for_yolo26.md) for all tasks, topics and options.

#### SSD object detection pipelines
The `ssdlite_mobilenet_v2` model of `pipeline_object.launch.py` and the other SSD samples is converted on your machine from the TensorFlow Object Detection API model with `ovc`.
The pipeline reads the TensorFlow outputs of the converted model directly. With `device:=NPU` the backbone runs on the NPU and the TensorFlow post-processing (NMS) on the CPU, because the NPU cannot compile its dynamic shapes; the device is then reported as `CPU,NPU`.

```bash
ros2 run openvino_node setup_models.sh --sample pipeline_object
ros2 launch openvino_node pipeline_object.launch.py
```

#### DeepLabv3 semantic segmentation pipelines
The `deeplabv3` model of `pipeline_segmentation.launch.py` and `pipeline_video.launch.py` is converted from the TensorFlow DeepLabv3 MobileNetV2 (Pascal VOC) model.

```bash
ros2 run openvino_node setup_models.sh --sample pipeline_segmentation
ros2 launch openvino_node pipeline_segmentation.launch.py
```

#### Text recognition (OCR) pipelines
The `TextRecognition` inference finds and reads the lines of text in the frame, or only inside the boxes of a detector, with the [PaddleOCR](https://github.com/PaddlePaddle/PaddleOCR) PP-OCRv6 models.
The models are converted on your machine by `export_ppocr.sh` (tiers `tiny`, `small` and `medium`). They are licensed by PaddlePaddle under Apache-2.0 and are not part of this repository.
The text lines are published in reading order on `/ros2_openvino_toolkit/recognized_texts`, and `image_text_server.launch.py` reads the text of an image on request.

```bash
ros2 run openvino_node setup_models.sh --sample pipeline_ocr --sample pipeline_ocr_roi
ros2 launch openvino_node pipeline_ocr.launch.py
ros2 launch openvino_node pipeline_ocr_roi.launch.py device:=GPU
```

See the [OCR tutorial](./doc/quick_start/tutorial_for_ocr.md) for the models, messages, service and options.

### Deploy in Local Environment
* Refer to the quick start document for [getting_started_with_ros2](./doc/quick_start/getting_started_with_ros2_ov2.0.md) for detailed installation & launching instructions.
* Refer to the quick start document for [yaml configuration guidance](./doc/quick_start/yaml_configuration_guide.md) for detailed configuration guidance.

### Deploy in Docker
* Refer to the [Jazzy docker instructions](./docker/ros2_jazzy/docker_instructions.md). For Humble and Lyrical, see the `ros2_humble` and `ros2_lyrical` branches.
* Refer to the quick start document for [yaml configuration guidance](./doc/quick_start/yaml_configuration_guide.md) for detailed configuration guidance.

### Install from Debian Packages
The toolkit can be packaged for ROS 2 Jazzy on Ubuntu 24.04 (amd64). The packages are built in a container, so Docker is the only build requirement.

|Package|Content|
|-----------------------|--------------------------------|
|`ros-jazzy-openvino-node`|Pipeline and service nodes, launch files, YAML configurations, labels, sample images, `setup_models.sh` and the individual model scripts it runs. Depends on all packages below.|
|`ros-jazzy-openvino-wrapper-lib`|OpenVINO pipeline library and headers|
|`ros-jazzy-openvino-param-lib`|YAML parameter library and headers|
|`ros-jazzy-openvino-msgs`|Pipeline messages and services|
|`ros-jazzy-object-msgs`|Object messages and services, built from the [object_msgs](./object_msgs) copy in this repository|

* Build the packages. They are written to `dist/`.
```bash
make package
```
* Install the packages on a system with ROS 2 Jazzy. OpenVINO 2026.5.0 is installed as a dependency from the Intel APT repository, which the first command enables.
```bash
sudo ./script/packaging/setup_openvino_apt.sh
sudo apt install ./dist/*.deb
source /opt/ros/jazzy/setup.bash
```
* Each `jazzy/<version>` release on GitHub also provides the packages as `ros-jazzy-openvino-toolkit_<version>_amd64.tar.gz`. Extract the archive and install the `.deb` files in the same way.
* The OpenVINO models are not part of the packages. Get them with `ros2 run openvino_node setup_models.sh`, see [Get the models](#get-the-models).
* `make test` builds the workspace, downloads the models to `.models/` and runs the unit tests in a container. Its colcon output goes to `.colcon-docker/`, separate from the `build/`, `install/` and `log/` of a local `colcon build`. Run `make help` for the other targets, for example `make test-package`, `make build` and `make lint`.

### Test in a Container
`make test-functional` and `make shell` run the Debian packages in a `ros:jazzy-ros-base` container, so no local ROS 2 installation is needed. Both install the packages from `dist/` (run `make package` first) and use the model cache `.models/` of `make test`.

|Target|Purpose|
|-----------------------|--------------------------------|
|`make test-functional`|Runs the CI pipelines (`sample/launch/*_ci_test.py`) of the downloadable models on the sample images, and those of the YOLO26 and PP-OCRv6 models that are in `.models/` (see the [YOLO26](./doc/quick_start/tutorial_for_yolo26.md#4-test) and [OCR](./doc/quick_start/tutorial_for_ocr.md#5-test) tutorials). A pipeline passes when it is created, reports no error and publishes on its topics. The OpenVINO device is `CPU`; select others with, for example, `make test-functional DEVICE="CPU GPU NPU AUTO"`. `JOBS` pipelines run at once, each in its own ROS domain (default 4 on `CPU`, 1 on other devices).|
|`make shell`|Opens a shell for manual tests. The X11 display, the GPU (`/dev/dri`) and the NPU (`/dev/accel`) of the host are passed to the container, and `intel-opencl-icd` and `rqt_image_view` are installed in addition (variable `SHELL_PACKAGES`).|

```bash
make shell
# inside the container
ros2 run openvino_node setup_models.sh --sample pipeline_image
ros2 launch openvino_node pipeline_image.launch.py device:=CPU
```
* With `GPU` or `NPU` in `DEVICE`, `make test-functional` installs the user-space drivers in the container with [install_drivers.sh](./script/packaging/install_drivers.sh):
  the GPU compute runtime, the Level Zero loader and the [Intel NPU driver](https://github.com/intel/linux-npu-driver) release that match the Ubuntu release of the container.
  A device whose node (`/dev/dri`, `/dev/accel`) or driver is missing is reported and its pipelines are not run.

  |Ubuntu (ROS 2)|GPU runtime and Level Zero loader|NPU driver|
  |---|---|---|
  |22.04 (Humble)|Intel graphics repository (`repositories.intel.com/gpu`)|1.26.0, the last release for 22.04; newer NPUs (Panther Lake and later) may need Ubuntu 24.04 or `DRIVER_DEBS`|
  |24.04 (Jazzy)|Intel graphics PPA of Ubuntu (`ppa:kobuk-team/intel-graphics`)|1.39.1|
  |26.04 (Lyrical)|Intel graphics PPA of Ubuntu (`ppa:kobuk-team/intel-graphics`)|1.39.1|

* `make shell` installs the `intel-opencl-icd` package of the distribution for `GPU`, which may not support recent GPUs; see the [OpenVINO GPU configuration](https://docs.openvino.ai/2026/get-started/install-openvino/configurations/configurations-intel-gpu.html) for newer drivers. Run `/src/script/packaging/install_drivers.sh GPU NPU` in the shell to install the same drivers as `make test-functional`.
* To use other drivers, put their `.deb` files in a directory and pass it with `DRIVER_DEBS`. `make test-functional` then installs them instead of those of `install_drivers.sh`, for example `make test-functional DEVICE=NPU DRIVER_DEBS=~/npu-driver`.
* To run the same pipelines against a local `colcon build` with the drivers of the host, source `install/setup.bash` and run `SKIP_INSTALL=1 DEVICE="CPU GPU NPU AUTO" script/packaging/test_functional.sh`.

### Security Scans

|Target|Purpose|
|-----------------------|--------------------------------|
|`make bandit`|Scans the Python files with [Bandit](https://bandit.readthedocs.io/).|
|`make trivy`|Scans the Docker image `ros2_openvino_image` (see the [Docker instructions](./docker/ros2_jazzy/docker_instructions.md)) with [Trivy](https://trivy.dev/); select another image with `SCAN_IMAGE=<image>`. All `HIGH` and `CRITICAL` vulnerabilities are reported. The target fails on secrets and on vulnerabilities that have a fix.|

## Reference
* Open_model_zoo: Refer to the OpenVINO document for [open_model_zoo](https://github.com/openvinotoolkit/open_model_zoo/tree/releases/2022/3) for detailed model structure and demo samples.
* OpenVINO api 2.0: Refer to the OpenVINO document for [OpenVINO_api_2.0](https://docs.openvino.ai/latest/openvino_2_0_transition_guide.html) for latest api 2.0 transition guide.

## FAQ
* How to get and run the [YOLO26](./doc/quick_start/tutorial_for_yolo26.md) models?
* How to read text with the [OCR](./doc/quick_start/tutorial_for_ocr.md) pipelines?
* [How to build OpenVINO by source?](https://github.com/openvinotoolkit/openvino/wiki#how-to-build)
* [How to build RealSense by source?](https://github.com/IntelRealSense/librealsense/blob/master/doc/installation.md)
* [What is the basic command of Docker CLI?](https://docs.docker.com/engine/reference/commandline/docker/)
* [What is the canonical C++ API for interacting with ROS?](https://docs.ros2.org/latest/api/rclcpp/)
<p><details><summary> How to change logging level?</summary>
  This project provides two logging levels: *DEBUG* & *INFO*.<br>
  You may follow the steps to change logging level:<br>

- Update ./openvino_wrapper_lib/CMakeLists.txt by uncommenting (for DEBUG level) or commenting (for INFO level) this line:
  ```code
  #add_definitions(-DLOG_LEVEL_DEBUG)
  ```
- Rebuild project<br>
  Refer to the corresponding quick-start documents to rebuild this project. e.g.:<br>
  ```code
  source /opt/ros/<ros-distro>/setup.bash
  colcon build --symlink-install
  ```
- Launch OpenVINO Node<br>
    You will see the logging is changed.
</details></p>

## Feedback
* Report questions, issues and suggestions, using: [issue](https://github.com/intel/ros2_openvino_toolkit/issues).

## More Information
* ROS2 OpenVINO description written in Chinese: <https://mp.weixin.qq.com/s/BgG3RGauv5pmHzV_hkVAdw>

_Any security issue should be reported using process at <https://01.org/security>._

