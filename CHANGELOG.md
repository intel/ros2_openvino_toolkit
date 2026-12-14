# Changelog

All notable changes to `ros2_openvino_toolkit` are documented in this file.
Each release section (`## [<version>]`) is published as the GitHub Release notes when tagging `<distro>/<version>` (for example `jazzy/2026.5.0-3`). Whenever a PR bumps a package version in `*/debian/changelog`, add a matching section here.

## [2026.5.0-4] - 2026-12-14

### Fixes
- Share a process-wide `ov::Core` instance via `Engines::EngineManager::sharedCore()` to prevent `libze_loader` `zeInitDrivers()` crashes when multiple `EngineManager` instances are created and destroyed in the same process on Ubuntu 26.04.
- Ignore ROS 2 Lyrical `rosidl_buffer` companion topics (`/_buf_*`) when checking lazy publisher creation in `Phase2ExtensibilityTest.RosTopicOutputCreatesPublishersLazily`.

## [2026.5.0-3] - 2026-12-09

### Highlights
- **OpenVINO 2026.x Runtime Alignment:**
  - `Engines::EngineManager` now owns a single shared `ov::Core` instance with engine-side device probing and reporting (`getAvailableDevices`, `getDeviceFullName`, `isDeviceAvailable`, `logAvailableDevices`).
  - Added OpenVINO compile-property configuration (`cache_dir`, `ov_properties`, `enable_performance_count`) under `OpenvinoCommon` / `Common` and per-inference YAML entries, mapped into `ov::AnyMap` for `ov::Core::compile_model`.
  - Added a thread-safe `ov::InferRequest` pool to `Engines::Engine`, automatically sized from `ov::optimal_number_of_infer_requests` in `THROUGHPUT` mode or from `ov::hint::num_requests`.
- **Downstream Extensibility (`openvino_wrapper_lib` / `openvino_param_lib`):**
  - Added `FramePacket` for multi-modal inputs (RGB, depth, named images, OpenVINO tensors, and typed metadata such as `CameraInfo`).
  - Replaced closed `if/else` dispatch in `PipelineManager` with `registerInputFactory`, `registerOutputFactory`, and `registerInferenceFactory` registries, and made `PipelineManager` and `ParamManager` directly constructible (non-singleton).
  - Added `BaseOutput::acceptAny` + `registerResultHandler<T>`, header-usable `model_inference_impl.hpp` for external result types, lazy ROS publisher initialization in `RosTopicOutput`, and modern CMake target exports (`openvino_wrapper_lib::openvino_wrapper_lib`, `openvino_param_lib::openvino_param_lib`).
- **ROS 2 Native Ergonomics:**
  - Rewrote `ComposablePipeline` as a working `rclcpp_lifecycle::LifecycleNode` registered with `rclcpp_components` and native ROS 2 parameters (`config_path`, `device`, `cache_dir`, `camera_topic`, `headless`).
  - Added `VisionMsgsOutput` (`VisionMsgsTopic`) publishing standard `vision_msgs/msg/Detection2DArray` and `vision_msgs/msg/Classification` topics.
  - Added C++ path/placeholder resolution (`<OPENVINO_NODE_SHARE>`, `<OPENVINO_DATA>`, `package://`, `${ENV_VAR}`, `~/`) and routed `slog` through ROS 2 `rcutils` logging (`openvino_toolkit`).
- **Bug Fixes & Documentation:**
  - Fixed non-square aspect-ratio padding in `BaseModel::extendFrameToInputRatio`, inverted `ModelAttribute::isVerified`, `ImageTopic` frame race/busy-spin, atomic `PipelineData::state` + `joinAll()`, `BaseFilter` token accumulation, and `pipeline_with_params` SIGINT shutdown.
  - Added `doc/developer_guide.md` and expanded model-free gtest + CI coverage.

### Packaging & Migration Notes
- New ROS 2 dependencies: `ros-<distro>-vision-msgs` and `ros-<distro>-rclcpp-lifecycle`.
- Fully backwards-compatible with existing `pipeline_with_params -config <yaml>` launch files and `object_msgs` subscribers.

## [2026.5.0-2] - 2026-12-09

### Highlights
- Added `TextRecognition` (OCR) inference for PaddleOCR PP-OCRv6 text detection and recognition models, publishing on `recognized_texts` (`object_msgs/msg/TextsStamped`) and via the `RecognizeText` service.
- Added `detection_model` inference parameter in `openvino_param_lib`, `export_ppocr.sh`, and OCR sample pipelines (`pipeline_ocr`, `pipeline_ocr_roi`, `image_text_server`).
- Passed `(0, 0, width, height)` as the initial frame ROI to root inferences and added explicit validation rejecting bare `HETERO` without target devices.

## [2026.5.0-1] - 2026-11-30

### Highlights
- Updated all packages to build against OpenVINO 2026.5.0 (package versions now track the OpenVINO release).
- Added Intel NPU support via `HETERO:NPU,CPU` affinity partitioning for `TopK` and downstream operations in YOLO26 and semantic segmentation models.
- Added unified `setup_models.sh` and Python virtual environment management for model exports.
