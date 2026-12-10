# Developer Guide

This guide describes the internal architecture of `ros2_openvino_toolkit`, how to link against it from downstream ROS 2 packages, how to add new models or inference tasks, and how to build and test changes.

## Package Layout

The repository contains six ROS 2 packages:

| Package | Directory | Role |
|---|---|---|
| `object_msgs` | [object_msgs](../object_msgs) | Perception message and service definitions (`ObjectsInBoxes`, `ObjectsInMasks`, keypoints, OBB, etc.) |
| `openvino_msgs` | [openvino_msgs](../openvino_msgs) | Pipeline management messages and services (`PipelineSrv`) |
| `openvino_param_lib` | [openvino_param_lib](../openvino_param_lib) | YAML configuration parser (`Params::ParamManager`) |
| `openvino_wrapper_lib` | [openvino_wrapper_lib](../openvino_wrapper_lib) | Core C++ runtime: `EngineManager`, `Engine`, `BaseModel`, `BaseInference`, `Pipeline`, `PipelineManager`, inputs, outputs, and services |
| `openvino_node` | [sample](../sample) | Executable ROS 2 nodes (`pipeline_with_params`, service servers/clients), launch files, sample YAMLs, and model setup scripts |
| `openvino_test` | [tests](../tests) | GTest unit tests and launch integration tests |

## Runtime Architecture

### Shared `ov::Core` and `EngineManager`

`Engines::EngineManager` ([engine_manager.hpp](../openvino_wrapper_lib/include/openvino_wrapper_lib/engines/engine_manager.hpp)) owns a **single shared `ov::Core`** instance per manager rather than creating a new `ov::Core` per model or compilation. This allows OpenVINO plugins, thread pools, and internal caches to be initialized once and shared across all models in a process.

Key capabilities on `EngineManager`:

- **Model loading:** `EngineManager::getCore()` and `EngineManager::readModel(path)` load IR/ONNX models using the shared `ov::Core`. `Models::BaseModel::modelInit(ov::Core&)` accepts this shared core (a zero-argument `modelInit()` overload remains for backwards compatibility using a shared default `ov::Core`).
- **Engine-side device probing and reporting:**
  - `getAvailableDevices()` queries `ov::Core::get_available_devices()`.
  - `getDeviceFullName(device)` queries `ov::device::full_name`.
  - `isDeviceAvailable(device)` validates concrete device strings (`CPU`, `GPU`, `GPU.0`, `NPU`, etc.) while allowing OpenVINO virtual devices (`AUTO`, `MULTI`, `HETERO`, `BATCH`).
  - `logAvailableDevices()` logs all detected devices and their full hardware names once per manager instance. When a requested concrete device is unavailable, `createEngine()` logs the list of available devices before compilation.
- **OpenVINO compile properties (`ov::AnyMap`):**
  `EngineManager::buildCompileProperties(common, infer)` converts `OpenvinoCommon`/`Common` and per-inference YAML settings (`cache_dir`, `enable_performance_count`, and `ov_properties`) into an `ov::AnyMap` passed to `ov::Core::compile_model(model, device, properties)`. Per-inference properties override global defaults.
- **Compiled model inspection:** `Engines::Engine` ([engine.hpp](../openvino_wrapper_lib/include/openvino_wrapper_lib/engines/engine.hpp)) holds both the `ov::InferRequest` and `ov::CompiledModel` (`getRequest()`, `getCompiledModel()`, `getDeviceName()` via `ov::execution_devices`).

### Pipeline Execution Model

1. **Configuration (`Params::ParamManager`):** Parses YAML files containing `Pipelines` and `OpenvinoCommon` (or `Common`) sections.
2. **Graph assembly (`PipelineManager` & `Pipeline`):** `PipelineManager::createPipeline()` instantiates the input, inferences, and outputs, wires edges from `connects`, and registers OpenVINO completion callbacks on each inference's `ov::InferRequest`.
3. **Thread & input synchronization:**
   - `Input::ImageTopic` protects its latest `cv::Mat` and ROS header with a `std::mutex` and `std::condition_variable` (waking `read()` when a frame arrives or when `stop()` is called) and honors `OpenvinoCommon.camera_topic` (defaulting to `/openvino_toolkit/image_raw`).
   - `PipelineManager::PipelineData::state` is atomic (`std::atomic<PipelineState>`). Calling `stopAll()` transitions all pipelines to `PipelineState_ThreadStopped` and unblocks `ImageTopic::read()`, and `joinAll()` cleanly joins all joinable pipeline threads.

## Using `openvino_wrapper_lib` in a Downstream Package

Both `openvino_param_lib` and `openvino_wrapper_lib` export modern CMake targets via `ament_export_targets` along with their transitive dependencies (`OpenVINO`, `OpenCV`, `rclcpp`, `cv_bridge`, `yaml_cpp_vendor`, `object_msgs`, `openvino_msgs`).

### `package.xml`

```xml
<depend>openvino_wrapper_lib</depend>
<depend>openvino_param_lib</depend>
```

### `CMakeLists.txt`

```cmake
find_package(ament_cmake REQUIRED)
find_package(openvino_wrapper_lib REQUIRED)
find_package(openvino_param_lib REQUIRED)

add_executable(my_inference_node src/my_inference_node.cpp)
target_link_libraries(my_inference_node
  openvino_wrapper_lib::openvino_wrapper_lib
  openvino_param_lib::openvino_param_lib
)
```

### Minimal C++ Usage

```cpp
#include <openvino_param_lib/param_manager.hpp>
#include <openvino_wrapper_lib/pipeline_manager.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("my_openvino_node");

  auto& pm = Params::ParamManager::getInstance();
  pm.parse("/path/to/pipeline.yaml");

  auto& manager = PipelineManager::getInstance();
  manager.getEngineManager().logAvailableDevices();
  for (const auto& p : pm.getPipelines()) {
    manager.createPipeline(p, node);
  }

  manager.runAll();
  rclcpp::spin(node);
  manager.stopAll();
  manager.joinAll();
  rclcpp::shutdown();
  return 0;
}
```

### Extending `PipelineManager` Without Modifying `openvino_wrapper_lib`

Downstream packages (such as RGB-D or grasp perception pipelines) can register custom inputs, inferences, and outputs directly on a local (non-singleton) `PipelineManager` instance:

- **Non-singleton instances:** Both `PipelineManager` and `Params::ParamManager` can be instantiated directly (while `getInstance()` remains available for legacy callers). Pass `&local_params.getCommon()` as the optional third argument to `createPipeline()`.
- **Factory registries:** Register custom components with `registerInputFactory(type, fn)`, `registerInferenceFactory(type, fn)`, and `registerOutputFactory(type, fn)` before calling `createPipeline()`.
- **Multi-modal `FramePacket` ([frame_packet.hpp](../openvino_wrapper_lib/include/openvino_wrapper_lib/frame_packet.hpp)):** Override `BaseInputDevice::readPacket(FramePacket&)`, `BaseInference::enqueuePacket(const FramePacket&, const cv::Rect&)`, and `Outputs::BaseOutput::feedPacket(const FramePacket&)` to pass synchronized `color`, `depth`, named `images`, `ov::Tensor` inputs, and typed `metadata` (e.g., `CameraInfo`) through `Pipeline::runOnce()`. Existing single-image components continue to work via default forwarding.
- **Decoupled custom results & `model_inference_impl.hpp`:** Include `openvino_wrapper_lib/inferences/model_inference_impl.hpp` to instantiate `ModelInference<YourModel, YourResult>` for external result types. When `Outputs::BaseOutput` does not have a built-in `accept()` overload for `YourResult`, `ModelInference::observeOutput()` automatically dispatches via `BaseOutput::acceptAny(getName(), results_)`, which custom outputs handle via `registerResultHandler<std::vector<YourResult>>(...)`.
- **Lazy ROS publishers:** `Outputs::RosTopicOutput` and `Outputs::VisionMsgsOutput` (`VisionMsgsTopic`) create ROS 2 publishers lazily on first publish, so only topics actually produced by the active pipeline are advertised.
- **Standard `vision_msgs` output (`VisionMsgsTopic`):** Add `VisionMsgsTopic` to `outputs:` / `connects:` to publish `vision_msgs/msg/Detection2DArray` (`vision_detections`, `vision_faces`, `vision_oriented_detections`) and `vision_msgs/msg/Classification` (`vision_classification`) alongside or instead of `object_msgs`.
- **Async `ov::InferRequest` pool:** `Engines::Engine` manages a thread-safe pool of `ov::InferRequest` slots (`getPoolSize()`, `getOptimalNumberOfRequests()`, `acquireRequestIndex()`, `releaseRequestIndex()`, `getRequest(idx)`), automatically sized from `ov::optimal_number_of_infer_requests` when `performance_mode: THROUGHPUT` (or `num_requests`) is configured.
- **C++ path & placeholder resolution:** `openvino_wrapper_lib::resolvePath()` resolves `<OPENVINO_NODE_SHARE>`, `<OPENVINO_DATA>`, `package://<pkg>/<path>`, `${ENV_VAR}`, and `~/` directly inside `PipelineManager::createPipeline()`, so unmodified YAML files work with `ros2 run` and composable nodes.
- **ROS 2 `rcutils` logging:** `slog::debug`/`info`/`warn`/`err` route through ROS 2 `rcutils` under logger name `openvino_toolkit`, enabling runtime log-level control (e.g. `--ros-args --log-level openvino_toolkit:=debug`).
- **Composable `LifecycleNode` (`ComposablePipeline`):** Registered with `rclcpp_components`, exposes `config_path`, `device`, `cache_dir`, `camera_topic`, and `headless` ROS 2 parameters, and maps `on_configure` → load/compile, `on_activate` → run, `on_deactivate` → stop/join, `on_cleanup` → release.

#### Running `ComposablePipeline` via `rclcpp_components`

```bash
# Terminal 1: start a ROS 2 component container
ros2 run rclcpp_components component_container

# Terminal 2: load ComposablePipeline with native ROS 2 parameters
ros2 component load /ComponentManager openvino_node ComposablePipeline \
  -p config_path:=package://openvino_node/param/pipeline_image.yaml \
  -p device:=CPU \
  -p headless:=true

# Drive lifecycle transitions
ros2 lifecycle set /composable_pipeline configure
ros2 lifecycle set /composable_pipeline activate
ros2 lifecycle set /composable_pipeline deactivate
ros2 lifecycle set /composable_pipeline cleanup
```

#### Using `Engine` Async Request Pooling in C++

```cpp
// Acquire an idle InferRequest slot from the pool (sized automatically in THROUGHPUT mode
// or via ov_properties: { num_requests: N }).
const size_t slot = engine->acquireRequestIndex();
auto& req = engine->getRequest(slot);
req.set_callback([engine, slot](std::exception_ptr) {
  // Decode output tensor on slot...
  engine->releaseRequestIndex(slot);
});
req.start_async();
```

## Adding a New Model or Inference Task

Prefer the modern `ov::preprocess::PrePostProcessor` + `ModelInference` pattern introduced with the YOLO26 models (see [yolo26_model.cpp](../openvino_wrapper_lib/src/models/yolo26_model.cpp) and [model_inference.hpp](../openvino_wrapper_lib/include/openvino_wrapper_lib/inferences/model_inference.hpp)) rather than manual pixel-loop preprocessing (`matU8ToBlob`):

1. **Model class (`openvino_wrapper_lib/include/.../models/` and `src/models/`):**
   - Subclass `Models::BaseModel` (or `Models::Yolo26Model` for Ultralytics-style single-input models).
   - Override `updateLayerProperty(std::shared_ptr<ov::Model>&)` to validate input/output shapes and attach an `ov::preprocess::PrePostProcessor` (BGR `u8` NHWC input → model layout/precision/scale).
   - Implement `enqueue(engine, frame, loc)` and `fetchResults(engine, results, threshold)` to decode output tensors into a `Result` subclass.
   - If the model requires device-specific graph adaptations (for example, NPU operator affinity), override `prepareForDevice(const std::string& device)`.
2. **Inference wrapper (`openvino_wrapper_lib/include/.../inferences/`):**
   - Define your `Result` type and typedef `ModelInference<YourModel, YourResult>`, adding the explicit template instantiation in [model_inference.cpp](../openvino_wrapper_lib/src/inferences/model_inference.cpp).
3. **Pipeline & Output wiring:**
   - Register the inference name/type in [pipeline_params.hpp](../openvino_wrapper_lib/include/openvino_wrapper_lib/pipeline_params.hpp) and [pipeline_manager.cpp](../openvino_wrapper_lib/src/pipeline_manager.cpp) using `createEngineForInference(...)` (so it automatically shares `ov::Core` and honors `cache_dir` / `ov_properties`).
   - Add an `accept(const std::vector<YourResult>&)` overload in [base_output.hpp](../openvino_wrapper_lib/include/openvino_wrapper_lib/outputs/base_output.hpp) and implement it in `RosTopicOutput`, `RvizOutput`, and `ImageWindowOutput` as needed.
4. **Build, config, and tests:**
   - Add new `.cpp` files to [openvino_wrapper_lib/CMakeLists.txt](../openvino_wrapper_lib/CMakeLists.txt).
   - Add a sample YAML under `sample/param/` and launch file under `sample/launch/` (reusing [launch_helpers.py](../sample/launch/launch_helpers.py)).
   - Add unit tests under [tests/src/lib/](../tests/src/lib) and register them with `custom_gtest(...)` in [tests/CMakeLists.txt](../tests/CMakeLists.txt).

## Configuring OpenVINO Runtime Properties

Both `OpenvinoCommon` (or `Common`) and individual `infers` entries accept `cache_dir` and `ov_properties`:

```yaml
Pipelines:
  - name: object
    inputs: [ImageTopic]
    infers:
      - name: ObjectDetection
        model: /path/to/model.xml
        engine: GPU
        cache_dir: /tmp/ov_cache
        ov_properties:
          performance_mode: LATENCY
          inference_precision: f16
    outputs: [RosTopic]
    connects:
      - left: ImageTopic
        right: [ObjectDetection]
      - left: ObjectDetection
        right: [RosTopic]

OpenvinoCommon:
  camera_topic: /camera/color/image_raw
  enable_performance_count: false
  ov_properties:
    inference_num_threads: 4
```

See the [YAML Configuration Guide](./quick_start/yaml_configuration_guide.md) for the full list of supported property aliases and passthrough behavior.

## Building, Testing, and Linting

The top-level [Makefile](../Makefile) provides containerized targets for ROS 2 Jazzy + OpenVINO 2026.5.0:

```bash
make build       # Build all packages with colcon + ccache
make test        # Build, download test models, and run all unittest_* gtests
make lint        # Run super-linter (clang-format, flake8, pylint, yamllint, markdownlint, etc.)
make lint-clang  # Run clang-format check only
make package     # Build Debian packages into dist/
```

For fast local formatting checks on modified C++ files:

```bash
clang-format --dry-run --Werror <files...>
```

> **Note for SELinux hosts (Fedora / RHEL):** If Docker reports `Permission denied` on bind-mounted `/src` files, pass `--security-opt label=disable` to `docker run` so the container can access the workspace without relabeling host files.

## Release Notes & Debian Versioning

See [.github/workflows/README.md](../.github/workflows/README.md) for the full CI workflow overview and step-by-step merge/backport/release runbook.

Each release is published as an immutable tag `<distro>/<version>` (for example `jazzy/2026.5.0-3`):

1. Bump the version in the relevant `*/debian/changelog` files (and matching `>=` pins in `*/debian/control`).
2. Add a matching `## [<version>] - YYYY-MM-DD` section to the top-level [CHANGELOG.md](../CHANGELOG.md).
3. CI (`Debian_Package`) verifies that `CHANGELOG.md` covers the current `debian/changelog` versions via `script/packaging/extract_release_notes.py --check`.
4. To promote a merged `main` PR to `ros2_jazzy`, `ros2_humble`, and `ros2_lyrical`, add the `backport` label (or `backport:jazzy` / `backport:humble` / `backport:lyrical`) before merging, or run the **Backport_to_Distros** workflow manually (`workflow_dispatch`). It opens cherry-pick PRs per distro (rewriting `ros-jazzy-`/`noble` in `debian/control` and `debian/changelog`), attaches `automated-backport` and `distro:<distro>` labels, and posts exact resolution commands if a conflict occurs. *(Configure an optional `BACKPORT_TOKEN` repository secret so backport PRs and their `distro:<distro>` labels auto-trigger CI immediately upon creation.)*
5. Any PR labeled `distro:humble`, `distro:jazzy`, or `distro:lyrical` runs **Distro_Integration_Test** (`.github/workflows/distro-integration-test.yml`), which executes OS-specific colcon build, model-free gtests, downstream CMake verification, `.deb` packaging + `test_debs.sh`, and CPU functional pipelines (`test_functional.sh`).
6. When a `<distro>/<version>` tag is pushed, the workflow extracts that section from `CHANGELOG.md` as the GitHub Release notes and uploads the `.tar.gz` bundle together with its `.sha256` checksum.
