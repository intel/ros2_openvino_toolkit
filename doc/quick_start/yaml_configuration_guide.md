# Introduction

The contents in .yaml config file should be well structured and follow the supported rules and entity names.

## Path placeholders
Write model and data locations with these placeholders or URIs instead of absolute paths. They are resolved automatically in C++ by `openvino_wrapper_lib` (for both `ros2 launch` and `ros2 run`, as well as `ComposablePipeline`):

|Placeholder / URI|Resolved to|
|---|---|
|`<OPENVINO_NODE_SHARE>`|Models directory root: `$OPENVINO_TOOLKIT_DIR`, else `$XDG_DATA_HOME/openvino_toolkit` (`~/.local/share/openvino_toolkit`), else `/opt/openvino_toolkit`|
|`<OPENVINO_DATA>`|Labels and sample images installed with the package (`share/openvino_node/data`)|
|`package://<pkg>/<path>`|File inside the installed share directory of ROS 2 package `<pkg>`|
|`${ENV_VAR}` / `~/`|Environment variable expansion and home directory expansion|

## Sample
### [pipeline_people.yaml](../../sample/param/pipeline_people.yaml)
```bash
Pipelines:
- name: people
  inputs: [StandardCamera]
  infers: 
    - name: FaceDetection
      model: <OPENVINO_NODE_SHARE>/models/intel/face-detection-adas-0001/FP16/face-detection-adas-0001.xml
      engine: CPU
      label: <OPENVINO_DATA>/labels/face_detection/face-detection-adas-0001.labels
      batch: 1
      confidence_threshold: 0.5
      enable_roi_constraint: true # set enable_roi_constraint to false if you don't want to make the inferred ROI (region of interest) constrained into the camera frame
    - name: AgeGenderRecognition
      model: <OPENVINO_NODE_SHARE>/models/intel/age-gender-recognition-retail-0013/FP32/age-gender-recognition-retail-0013.xml
      engine: CPU
      batch: 16
    - name: EmotionRecognition
      model: <OPENVINO_NODE_SHARE>/models/intel/emotions-recognition-retail-0003/FP32/emotions-recognition-retail-0003.xml
      engine: CPU
      label: <OPENVINO_DATA>/labels/emotions-recognition/FP32/emotions-recognition-retail-0003.labels
      batch: 16
    - name: HeadPoseEstimation
      model: <OPENVINO_NODE_SHARE>/models/intel/head-pose-estimation-adas-0001/FP32/head-pose-estimation-adas-0001.xml
      engine: CPU
      batch: 16
  outputs: [ImageWindow, RosTopic, RViz]
  connects:
    - left: StandardCamera
      right: [FaceDetection]
    - left: FaceDetection
      right: [AgeGenderRecognition, EmotionRecognition, HeadPoseEstimation, ImageWindow, RosTopic, RViz]
    - left: AgeGenderRecognition
      right: [ImageWindow, RosTopic, RViz]
    - left: EmotionRecognition
      right: [ImageWindow, RosTopic, RViz]
    - left: HeadPoseEstimation
      right: [ImageWindow, RosTopic, RViz]

Common:
```
## Interface Description

### Specify pipeline name
The name value of this pipeline can be anything other than null.

### Specify inputs
**Note:** The input parameter can only have one value.</br>
Currently, options for inputs are:

|Input Option|Description|Configuration|
|--------------------|------------------------------------------------------------------|-----------------------------------------|
|StandardCamera|Any RGB camera with USB port support. Currently only the first USB camera is used if many are connected.|```inputs: [StandardCamera]```|
|RealSenseCamera| Deprecated alias of `RealSenseCameraTopic`: reads `/openvino_toolkit/image_raw`, published by the RealSense ROS node (`camera:=realsense`). The toolkit no longer links librealsense.|```inputs: [RealSenseCamera]```|
|RealSenseCameraTopic| Any ROS topic which is structured in image message.|```inputs: [RealSenseCameraTopic]```|
|Image| Any image file which can be parsed by openCV, such as .png, .jpeg.|```inputs: [Image]```|
|Video| Any video file which can be parsed by openCV.|```inputs: [Video]```|
|IpCamera| Any RTSP server which can push video stream.|```inputs: [IpCamera]```|

**Note:** Please refer to this opensource repo [RTSP_server_install_guide](https://github.com/EasyDarwin/EasyDarwin) to install RTSP server for IP Camera input.

### Specify input_path
The input_path needs to be specified when the input is Image, Video or IP Camera.

|Input Option|Configuration|
|--------------------|------------------------------------------------------------------|
|Image|```input_path: to/be/set/image_path```|
|Video|```input_path: to/be/set/video_path```|
|IpCamera|```input_path: "rtsp://localhost/test"```|

### Specify infers
The Inference Engine is a set of C++ classes that provides an API to read the Intermediate Representation, set the input and output formats, and execute the model on devices.

* #### name
The name of the inference engine needs to be specified here. Currently, the following inference features are supported:

|Inference|Description|
|-----------------------|------------------------------------------------------------------|
|FaceDetection|Object Detection task applied to face recognition using a sequence of neural networks.|
|EmotionRecognition| Emotion recognition based on detected face image.|
|AgeGenderRecognition| Age and gender recognition based on detected face image.|
|HeadPoseEstimation| Head pose estimation based on detected face image.|
|ObjectDetection| Object detection based on SSD-based or YOLO26 trained models.|
|VehicleDetection| Vehicle and passenger detection based on Intel models.|
|ObjectSegmentation| Semantic segmentation, a class for each pixel.|
|ObjectSegmentationInstance| Object detection with a mask for each object.|
|KeypointDetection| Detection of persons and their body keypoints, based on YOLO26 pose models.|
|OrientedObjectDetection| Object detection with rotated bounding boxes, based on YOLO26 OBB models.|
|ImageClassification| Classification of the whole frame, based on YOLO26 classification models.|
|DepthEstimation| Depth of each pixel of the frame, based on YOLO26 depth models.|
|TextRecognition| Detection and recognition of the text lines in the frame or in upstream detections, based on PaddleOCR PP-OCRv6 models. See the [OCR tutorial](./tutorial_for_ocr.md).|

* #### model_type
The kind of model, for the inferences that support several kinds. Without it, `SSD` is used.

|Inference|Values|
|---|---|
|ObjectDetection|`SSD` (default), `yolo26`, `yolov5`, `yolov8`|
|ObjectSegmentation|`yolo26`; any other value selects the Open Model Zoo models|
|ObjectSegmentationInstance|`yolo26`; any other value selects the YOLOv8 segmentation output|

See the [YOLO26 tutorial](./tutorial_for_yolo26.md) for the `yolo26` models.

* #### model
The path of the model needs to be specified here. The scheme below illustrates the typical workflow for deploying a trained deep learning model.
![trained deep learning model](../../data/images/CVSDK_Flow.png "trained deep learning model")

* #### detection_model
The text detection model of `TextRecognition`; `model` is then the text recognition model. Without it, each input of `TextRecognition`, i.e. the frame or each upstream detection, is read as one text line.
```yaml
    - name: TextRecognition
      model: <OPENVINO_NODE_SHARE>/models/ppocr/PP-OCRv6_small/FP16/PP-OCRv6_small_rec.xml
      detection_model: <OPENVINO_NODE_SHARE>/models/ppocr/PP-OCRv6_small/FP16/PP-OCRv6_small_det.xml
```

* #### engine
The OpenVINO device the model runs on. Any device name reported by OpenVINO is accepted:

|Value|Device|
|---|---|
|`CPU`|Intel CPU|
|`GPU`, `GPU.0`, `GPU.1`|Intel integrated or discrete GPU (`GPU` selects the first one)|
|`NPU`|Intel NPU (Core Ultra processors)|
|`AUTO`, `AUTO:GPU,CPU`, `HETERO:GPU,CPU`|OpenVINO virtual devices|

To try a different device without editing the file, pass `device:=<value>` to any sample launch file, e.g. `ros2 launch openvino_node pipeline_image.launch.py device:=NPU`. It replaces the `engine` value of every model in the pipeline.

The device actually used is printed at startup and drawn on the output image next to the FPS.

* #### label
The file with the class names of the model, one per line, where line N (starting at 0) is the name of class id N. It is used by FaceDetection, ObjectDetection, EmotionRecognition, ObjectSegmentationInstance, KeypointDetection, OrientedObjectDetection and ImageClassification; the other inferences do not need it.

For TextRecognition, it is the character list exported with the recognition model (`PP-OCRv6_<tier>_rec.labels`) and is required. A list that does not match the model is rejected at start-up.

The file must match the model. For example, `ssdlite_mobilenet_v2` is trained on COCO and needs `coco_91cl_bkgr.labels`; with a Pascal VOC list a person is reported as `aeroplane`. A warning is printed at start-up when the file cannot be read, and at run time when the model reports a class id that the file does not cover.

* #### batch
Enable dynamic batch size for the inference engine net.

For TextRecognition, it is the number of inputs read per frame: 1 when it reads the frame, more when it reads the boxes of an upstream detection, e.g. 16.

* #### cache_dir (optional)
Directory for OpenVINO compiled-model caching (`ov::cache_dir`), which avoids recompiling GPU/NPU kernels on subsequent startups. Can also be set globally under `OpenvinoCommon` / `Common` and overridden per inference.

* #### ov_properties (optional)
Key-value map of OpenVINO runtime compile properties passed to `ov::Core::compile_model` (can be set globally under `OpenvinoCommon` / `Common` and overridden per inference). Common aliases include `performance_mode` (`LATENCY`, `THROUGHPUT`, `CUMULATIVE_THROUGHPUT`), `execution_mode` (`PERFORMANCE`, `ACCURACY`), `inference_precision` (e.g. `f16`, `f32`), `num_streams` (`AUTO`, `NUMA`, or integer), `inference_num_threads`, `num_requests`, `enable_profiling`, and `cache_dir`. Any other key is forwarded directly to OpenVINO as a raw property.

```yaml
ov_properties:
  performance_mode: LATENCY
  inference_num_threads: 4
```

### Specify outputs
**Note:** The output parameter can be one or more.</br>
Currently, the output options are:

|Option|Description|Configuration|
|--------------------|-----------------------------------------------------|---------------------------------------------|
|ImageWindow| Window showing results|```outputs: [ImageWindow, RosTopic, RViz]```|
|RosTopic| Publish `object_msgs` topics (created lazily for active inferences)|```outputs: [ImageWindow, RosTopic, RViz]```|
|VisionMsgsTopic| Publish standard `vision_msgs` topics (`Detection2DArray`, `Classification`, created lazily)|```outputs: [VisionMsgsTopic]```|
|RViz| Display the result in rviz|```outputs: [ImageWindow, RosTopic, RViz]```|
|RosService| Return the result as the response of the service node, e.g. of `image_text_server`|```outputs: [RosService]```|

### Specify confidence_threshold
Set the threshold of detection probability.

### Specify connects
The topology of a pipe can only have one value on the left and multiple values on the right. The value of the first left node should be the same as the specified **inputs**.

A filter on the right passes only some detections of the left inference on, e.g. to read the text of the boxes of one class:
```yaml
    - left: ObjectDetection
      right: [{TextRecognition: label == book}, RosTopic, RViz]
```

### Specify OpenvinoCommon (or Common)
Global settings shared across pipelines can be placed under `OpenvinoCommon:` (or `Common:`). Per-inference `cache_dir` and `ov_properties` values override the global defaults.

|Field|Type|Description|
|---|---|---|
|`camera_topic`|string|Input image topic for `ImageTopic` / `RealSenseCameraTopic` (defaults to `/openvino_toolkit/image_raw` when omitted).|
|`enable_performance_count`|bool|When `true`, enables OpenVINO profiling (`ov::enable_profiling`).|
|`cache_dir`|string|Default directory for OpenVINO compiled-model caching (`ov::cache_dir`).|
|`ov_properties`|map|Default OpenVINO compile properties passed to `ov::Core::compile_model`.|

```yaml
OpenvinoCommon:
  camera_topic: /camera/color/image_raw
  enable_performance_count: false
  cache_dir: /tmp/ov_cache
  ov_properties:
    performance_mode: LATENCY
```
