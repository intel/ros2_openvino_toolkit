// Copyright (c) 2018-2022 Intel Corporation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @brief a header file with declaration of Pipeline Manager class
 * @file pipeline_manager.cpp
 */

#include <openvino_param_lib/param_manager.hpp>
#include <memory>
#include <string>
#include <utility>
#include <map>

#include "openvino_wrapper_lib/models/vehicle_attribs_detection_model.hpp"
#include "openvino_wrapper_lib/models/license_plate_detection_model.hpp"
#include "openvino_wrapper_lib/models/person_reidentification_model.hpp"
#include "openvino_wrapper_lib/models/person_attribs_detection_model.hpp"
#include "openvino_wrapper_lib/inferences/vehicle_attribs_detection.hpp"
#include "openvino_wrapper_lib/inferences/license_plate_detection.hpp"
#include "openvino_wrapper_lib/inferences/person_reidentification.hpp"
#include "openvino_wrapper_lib/inferences/person_attribs_detection.hpp"
#include "openvino_wrapper_lib/inferences/face_detection.hpp"
#include "openvino_wrapper_lib/models/face_detection_model.hpp"
#include "openvino_wrapper_lib/inferences/age_gender_detection.hpp"
#include "openvino_wrapper_lib/models/age_gender_detection_model.hpp"
#include "openvino_wrapper_lib/inferences/emotions_detection.hpp"
#include "openvino_wrapper_lib/models/emotion_detection_model.hpp"
#include "openvino_wrapper_lib/inferences/head_pose_detection.hpp"
#include "openvino_wrapper_lib/models/head_pose_detection_model.hpp"
#include "openvino_wrapper_lib/models/object_detection_yolov5_model.hpp"
#include "openvino_wrapper_lib/models/object_detection_yolov8_model.hpp"
#include "openvino_wrapper_lib/models/object_detection_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/object_detection_ssd_model.hpp"
#include "openvino_wrapper_lib/inferences/object_segmentation.hpp"
#include "openvino_wrapper_lib/inferences/object_segmentation_instance.hpp"
#include "openvino_wrapper_lib/models/object_segmentation_model.hpp"
#include "openvino_wrapper_lib/models/object_segmentation_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/object_segmentation_instance_model.hpp"
#include "openvino_wrapper_lib/models/object_segmentation_instance_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/keypoint_detection_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/oriented_object_detection_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/image_classification_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/depth_estimation_yolo26_model.hpp"
#include "openvino_wrapper_lib/inputs/base_input.hpp"
#include "openvino_wrapper_lib/inputs/image_input.hpp"
#include "openvino_wrapper_lib/inputs/realsense_camera_topic.hpp"
#include "openvino_wrapper_lib/inputs/standard_camera.hpp"
#include "openvino_wrapper_lib/inputs/ip_camera.hpp"
#include "openvino_wrapper_lib/inputs/video_input.hpp"
#include "openvino_wrapper_lib/outputs/image_window_output.hpp"
#include "openvino_wrapper_lib/outputs/ros_topic_output.hpp"
#include "openvino_wrapper_lib/outputs/rviz_output.hpp"
#include "openvino_wrapper_lib/outputs/ros_service_output.hpp"
#include "openvino_wrapper_lib/pipeline.hpp"
#include "openvino_wrapper_lib/pipeline_manager.hpp"
#include "openvino_wrapper_lib/pipeline_params.hpp"
#include "openvino_wrapper_lib/services/pipeline_processing_server.hpp"
#include "openvino_wrapper_lib/engines/engine_manager.hpp"
std::shared_ptr<Pipeline> PipelineManager::createPipeline(const Params::ParamManager::PipelineRawData& params,
                                                          rclcpp::Node::SharedPtr node)
{
  if (params.name == "") {
    throw std::logic_error("The name of pipeline won't be empty!");
  }

  std::shared_ptr<Pipeline> pipeline = std::make_shared<Pipeline>(params.name);
  pipeline->getParameters()->update(params);

  PipelineData data;
  data.parent_node = node;
  data.pipeline = pipeline;
  data.params = params;
  data.state = PipelineState_ThreadNotCreated;

  auto inputs = parseInputDevice(data);
  if (inputs.size() != 1) {
    slog::err << "currently one pipeline only supports ONE input." << slog::endl;
    return nullptr;
  }
  for (auto it = inputs.begin(); it != inputs.end(); ++it) {
    pipeline->add(it->first, it->second);
    auto node = it->second->getHandler();
    if (node != nullptr) {
      data.spin_nodes.emplace_back(node);
    }
  }

  auto outputs = parseOutput(data);
  for (auto it = outputs.begin(); it != outputs.end(); ++it) {
    pipeline->add(it->first, it->second);
  }

  auto infers = parseInference(params);
  for (auto it = infers.begin(); it != infers.end(); ++it) {
    pipeline->add(it->first, it->second);
  }

  slog::info << "Updating connections ..." << slog::endl;
  for (auto it = params.connects.begin(); it != params.connects.end(); ++it) {
    pipeline->add(it->first, it->second);
  }

  pipelines_.insert({ params.name, data });

  pipeline->setCallback();
  slog::info << "One Pipeline Created!" << slog::endl;
  pipeline->printPipeline();
  return pipeline;
}

std::map<std::string, std::shared_ptr<Input::BaseInputDevice>>
PipelineManager::parseInputDevice(const PipelineData& pdata)
{
  std::map<std::string, std::shared_ptr<Input::BaseInputDevice>> inputs;
  for (auto& name : pdata.params.inputs) {
    slog::info << "Parsing InputDevice: " << name << slog::endl;
    std::shared_ptr<Input::BaseInputDevice> device = nullptr;
    if (name == kInputType_RealSenseCamera) {
      // No librealsense link, so the binaries work with any librealsense2 version.
      slog::warn << "Input " << name << " is deprecated and reads the camera topic /openvino_toolkit/image_raw; "
                 << "start realsense2_camera (e.g. launch with camera:=realsense) and use " << kInputType_CameraTopic
                 << " instead." << slog::endl;
      device = std::make_shared<Input::RealSenseCameraTopic>(pdata.parent_node);
    } else if (name == kInputType_StandardCamera) {
      device = std::make_shared<Input::StandardCamera>(pdata.params.input_meta);
    } else if (name == kInputType_IpCamera) {
      if (pdata.params.input_meta != "") {
        device = std::make_shared<Input::IpCamera>(pdata.params.input_meta);
      }
    } else if (name == kInputType_CameraTopic || name == kInputType_ImageTopic) {
      device = std::make_shared<Input::RealSenseCameraTopic>(pdata.parent_node);
    } else if (name == kInputType_Video) {
      if (pdata.params.input_meta != "") {
        device = std::make_shared<Input::Video>(pdata.params.input_meta);
      }
    } else if (name == kInputType_Image) {
      if (pdata.params.input_meta != "") {
        device = std::make_shared<Input::Image>(pdata.params.input_meta);
      }
    } else {
      slog::err << "Invalid input device name: " << name << slog::endl;
    }

    if (device != nullptr) {
      device->initialize();
      inputs.insert({ name, device });
      slog::info << " ... Adding one Input device: " << name << slog::endl;
    }
  }

  return inputs;
}

std::map<std::string, std::shared_ptr<Outputs::BaseOutput>> PipelineManager::parseOutput(const PipelineData& pdata)
{
  std::map<std::string, std::shared_ptr<Outputs::BaseOutput>> outputs;
  for (auto& name : pdata.params.outputs) {
    slog::info << "Parsing Output: " << name << slog::endl;
    std::shared_ptr<Outputs::BaseOutput> object = nullptr;
    if (name == kOutputType_RosTopic) {
      object = std::make_shared<Outputs::RosTopicOutput>(pdata.params.name, pdata.parent_node);
    } else if (name == kOutputType_ImageWindow) {
      object = std::make_shared<Outputs::ImageWindowOutput>(pdata.params.name);
    } else if (name == kOutputType_RViz) {
      object = std::make_shared<Outputs::RvizOutput>(pdata.params.name, pdata.parent_node);
    } else if (name == kOutputType_RosService) {
      object = std::make_shared<Outputs::RosServiceOutput>(pdata.params.name);
    } else {
      slog::err << "Invalid output name: " << name << slog::endl;
    }
    if (object != nullptr) {
      outputs.insert({ name, object });
      slog::info << " ... Adding one Output: " << name << slog::endl;
    }
  }

  return outputs;
}

std::map<std::string, std::shared_ptr<openvino_wrapper_lib::BaseInference>>
PipelineManager::parseInference(const Params::ParamManager::PipelineRawData& params)
{
  std::map<std::string, std::shared_ptr<openvino_wrapper_lib::BaseInference>> inferences;
  for (auto& infer : params.infers) {
    if (infer.name.empty() || infer.model.empty()) {
      continue;
    }
    slog::info << "Parsing Inference: " << infer.name << slog::endl;
    std::shared_ptr<openvino_wrapper_lib::BaseInference> object = nullptr;

    if (infer.name == kInferType_FaceDetection) {
      object = createFaceDetection(infer);
    } else if (infer.name == kInferType_AgeGenderRecognition) {
      object = createAgeGenderRecognition(infer);
    } else if (infer.name == kInferType_EmotionRecognition) {
      object = createEmotionRecognition(infer);
    } else if (infer.name == kInferType_HeadPoseEstimation) {
      object = createHeadPoseEstimation(infer);
    } else if (infer.name == kInferType_ObjectDetection) {
      object = createObjectDetection(infer);
    } else if (infer.name == kInferType_ObjectSegmentation) {
      object = createObjectSegmentation(infer);
    } else if (infer.name == kInferType_ObjectSegmentationInstance) {
      object = createObjectSegmentationInstance(infer);
    } else if (infer.name == kInferType_PersonReidentification) {
      object = createPersonReidentification(infer);
    } else if (infer.name == kInferType_PersonAttribsDetection) {
      object = createPersonAttribsDetection(infer);
    } else if (infer.name == kInferType_VehicleAttribsDetection) {
      object = createVehicleAttribsDetection(infer);
    } else if (infer.name == kInferType_LicensePlateDetection) {
      object = createLicensePlateDetection(infer);
    } else if (infer.name == kInferType_KeypointDetection) {
      object =
          createModelInference<openvino_wrapper_lib::KeypointDetection, Models::KeypointDetectionYolo26Model>(infer);
    } else if (infer.name == kInferType_OrientedObjectDetection) {
      object = createModelInference<openvino_wrapper_lib::OrientedObjectDetection,
                                    Models::OrientedObjectDetectionYolo26Model>(infer);
    } else if (infer.name == kInferType_ImageClassification) {
      object = createModelInference<openvino_wrapper_lib::ImageClassification, Models::ImageClassificationYolo26Model>(
          infer);
    } else if (infer.name == kInferType_DepthEstimation) {
      object = createModelInference<openvino_wrapper_lib::DepthEstimation, Models::DepthEstimationYolo26Model>(infer);
    } else {
      slog::err << "Invalid inference name: " << infer.name << slog::endl;
    }

    if (object != nullptr) {
      inferences.insert({ infer.name, object });
      slog::info << " ... Adding one Inference: " << infer.name << slog::endl;
    }
  }

  return inferences;
}

std::shared_ptr<Engines::Engine> PipelineManager::createEngineForInference(
    const Params::ParamManager::InferenceRawData& infer, const std::shared_ptr<Models::BaseModel>& model)
{
  model->modelInit(engine_manager_.getCore());
  const ov::AnyMap properties =
      Engines::EngineManager::buildCompileProperties(Params::ParamManager::getInstance().getCommon(), infer);
  return engine_manager_.createEngine(infer.engine, model, properties);
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createFaceDetection(const Params::ParamManager::InferenceRawData& infer)
{
  return createObjectDetection(infer);
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createAgeGenderRecognition(const Params::ParamManager::InferenceRawData& param)
{
  auto model = std::make_shared<Models::AgeGenderDetectionModel>(param.label, param.model, param.batch);
  auto engine = createEngineForInference(param, model);
  auto infer = std::make_shared<openvino_wrapper_lib::AgeGenderDetection>();
  infer->loadNetwork(model);
  infer->loadEngine(engine);

  return infer;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createEmotionRecognition(const Params::ParamManager::InferenceRawData& param)
{
  auto model = std::make_shared<Models::EmotionDetectionModel>(param.label, param.model, param.batch);
  auto engine = createEngineForInference(param, model);
  auto infer = std::make_shared<openvino_wrapper_lib::EmotionsDetection>();
  infer->loadNetwork(model);
  infer->loadEngine(engine);

  return infer;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createHeadPoseEstimation(const Params::ParamManager::InferenceRawData& param)
{
  auto model = std::make_shared<Models::HeadPoseDetectionModel>(param.label, param.model, param.batch);
  auto engine = createEngineForInference(param, model);
  auto infer = std::make_shared<openvino_wrapper_lib::HeadPoseDetection>();
  infer->loadNetwork(model);
  infer->loadEngine(engine);

  return infer;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createObjectDetection(const Params::ParamManager::InferenceRawData& infer)
{
  std::shared_ptr<Models::ObjectDetectionModel> object_detection_model;
  std::shared_ptr<openvino_wrapper_lib::ObjectDetection> object_inference_ptr;
  slog::debug << "for test in createObjectDetection()" << slog::endl;
  if (infer.model_type == kInferType_ObjectDetectionTypeSSD) {
    object_detection_model = std::make_shared<Models::ObjectDetectionSSDModel>(infer.label, infer.model, infer.batch);
  } else if (infer.model_type == kInferType_ObjectDetectionTypeYolov5) {
    object_detection_model =
        std::make_shared<Models::ObjectDetectionYolov5Model>(infer.label, infer.model, infer.batch);
  } else if (infer.model_type == kInferType_ObjectDetectionTypeYolov8) {
    object_detection_model =
        std::make_shared<Models::ObjectDetectionYolov8Model>(infer.label, infer.model, infer.batch);
  } else if (infer.model_type == kInferType_ModelTypeYolo26) {
    object_detection_model =
        std::make_shared<Models::ObjectDetectionYolo26Model>(infer.label, infer.model, infer.batch);
  } else {
    throw std::logic_error("Unknown model_type for " + infer.name + ": " + infer.model_type);
  }

  slog::debug << "for test in createObjectDetection(), Created SSDModel" << slog::endl;
  object_inference_ptr = std::make_shared<openvino_wrapper_lib::ObjectDetection>(
      infer.enable_roi_constraint, infer.confidence_threshold);  // To-do threshold configuration
  slog::debug << "for test in createObjectDetection(), before modelInit()" << slog::endl;
  auto object_detection_engine = createEngineForInference(infer, object_detection_model);
  slog::debug << "for test in createObjectDetection(), before loadNetwork" << slog::endl;
  object_inference_ptr->loadNetwork(object_detection_model);
  object_inference_ptr->loadEngine(object_detection_engine);
  slog::debug << "for test in createObjectDetection(), OK" << slog::endl;
  return object_inference_ptr;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createObjectSegmentation(const Params::ParamManager::InferenceRawData& infer)
{
  std::shared_ptr<Models::ObjectSegmentationModel> model;
  if (infer.model_type == kInferType_ModelTypeYolo26) {
    model = std::make_shared<Models::ObjectSegmentationYolo26Model>(infer.label, infer.model, infer.batch);
  } else {
    model = std::make_shared<Models::ObjectSegmentationModel>(infer.label, infer.model, infer.batch);
  }
  auto engine = createEngineForInference(infer, model);
  slog::info << "Segmentation Engine initialized." << slog::endl;
  auto segmentation_inference_ptr =
      std::make_shared<openvino_wrapper_lib::ObjectSegmentation>(infer.confidence_threshold);
  slog::info << "Segmentation Inference instanced." << slog::endl;
  segmentation_inference_ptr->loadNetwork(model);
  segmentation_inference_ptr->loadEngine(engine);

  return segmentation_inference_ptr;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createObjectSegmentationInstance(const Params::ParamManager::InferenceRawData& infer)
{
  std::shared_ptr<Models::ObjectSegmentationInstanceModel> model;
  if (infer.model_type == kInferType_ModelTypeYolo26) {
    slog::info << "Model Type: kInferType_ModelTypeYolo26" << slog::endl;
    model = std::make_shared<Models::ObjectSegmentationInstanceYolo26Model>(infer);
  } else {
    slog::info << "Model Type: kInferType_ObjectSegmentationTypeYolo" << slog::endl;
    model = std::make_shared<Models::ObjectSegmentationInstanceModel>(infer);
  }
  auto engine = createEngineForInference(infer, model);
  slog::info << "Engine initialized for Instance Segmentation." << slog::endl;
  auto segmentation_inference_ptr =
      std::make_shared<openvino_wrapper_lib::ObjectSegmentationInstance>(infer.confidence_threshold);
  slog::info << "Segmentation Inference instanced." << slog::endl;
  segmentation_inference_ptr->loadNetwork(model);
  segmentation_inference_ptr->loadEngine(engine);

  return segmentation_inference_ptr;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createPersonReidentification(const Params::ParamManager::InferenceRawData& infer)
{
  std::shared_ptr<Models::PersonReidentificationModel> person_reidentification_model;
  std::shared_ptr<openvino_wrapper_lib::PersonReidentification> reidentification_inference_ptr;
  slog::debug << "for test in createPersonReidentification()" << slog::endl;
  person_reidentification_model =
      std::make_shared<Models::PersonReidentificationModel>(infer.label, infer.model, infer.batch);
  auto person_reidentification_engine = createEngineForInference(infer, person_reidentification_model);
  slog::info << "Reidentification model initialized" << slog::endl;
  reidentification_inference_ptr =
      std::make_shared<openvino_wrapper_lib::PersonReidentification>(infer.confidence_threshold);
  slog::debug << "for test in createPersonReidentification(), before loadNetwork" << slog::endl;
  reidentification_inference_ptr->loadNetwork(person_reidentification_model);
  reidentification_inference_ptr->loadEngine(person_reidentification_engine);
  slog::debug << "for test in createPersonReidentification(), OK" << slog::endl;

  return reidentification_inference_ptr;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createVehicleAttribsDetection(const Params::ParamManager::InferenceRawData& infer)
{
  auto model = std::make_shared<Models::VehicleAttribsDetectionModel>(infer.label, infer.model, infer.batch);
  auto engine = createEngineForInference(infer, model);
  auto vehicle_attribs_ptr = std::make_shared<openvino_wrapper_lib::VehicleAttribsDetection>();
  vehicle_attribs_ptr->loadNetwork(model);
  vehicle_attribs_ptr->loadEngine(engine);

  return vehicle_attribs_ptr;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createLicensePlateDetection(const Params::ParamManager::InferenceRawData& infer)
{
  auto model = std::make_shared<Models::LicensePlateDetectionModel>(infer.label, infer.model, infer.batch);
  auto engine = createEngineForInference(infer, model);
  auto license_plate_ptr = std::make_shared<openvino_wrapper_lib::LicensePlateDetection>();
  license_plate_ptr->loadNetwork(model);
  license_plate_ptr->loadEngine(engine);

  return license_plate_ptr;
}

std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createPersonAttribsDetection(const Params::ParamManager::InferenceRawData& infer)
{
  auto model = std::make_shared<Models::PersonAttribsDetectionModel>(infer.label, infer.model, infer.batch);
  slog::debug << "for test in createPersonAttributesDetection()" << slog::endl;
  auto engine = createEngineForInference(infer, model);
  auto attribs_inference_ptr =
      std::make_shared<openvino_wrapper_lib::PersonAttribsDetection>(infer.confidence_threshold);
  attribs_inference_ptr->loadNetwork(model);
  attribs_inference_ptr->loadEngine(engine);

  return attribs_inference_ptr;
}

template <typename InferenceT, typename ModelT>
std::shared_ptr<openvino_wrapper_lib::BaseInference>
PipelineManager::createModelInference(const Params::ParamManager::InferenceRawData& infer)
{
  auto model = std::make_shared<ModelT>(infer);
  auto engine = createEngineForInference(infer, model);
  auto inference = std::make_shared<InferenceT>(infer.confidence_threshold);
  inference->loadNetwork(model);
  inference->loadEngine(engine);

  return inference;
}

void PipelineManager::threadPipeline(const std::string& name)
{
  PipelineData& p = pipelines_[name];
  while (p.state.load() != PipelineState_ThreadStopped && p.pipeline != nullptr) {
    if (p.state.load() == PipelineState_ThreadRunning) {
      p.pipeline->runOnce();
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
}

void PipelineManager::runAll()
{
  for (auto it = pipelines_.begin(); it != pipelines_.end(); ++it) {
    if (it->second.state.load() != PipelineState_ThreadRunning) {
      it->second.state.store(PipelineState_ThreadRunning);
    }
    if (it->second.thread == nullptr) {
      it->second.thread = std::make_shared<std::thread>(&PipelineManager::threadPipeline, this, it->first);
    }
    // Consider of saving CPU loads, the spin thread is moved out from pipeline manager,
    // which is supposed to be handled by the upper-level applications.
    // (see @file pipeline_with_params.cpp for the calling sample.)
  }
}

void PipelineManager::stopAll()
{
  for (auto it = pipelines_.begin(); it != pipelines_.end(); ++it) {
    it->second.state.store(PipelineState_ThreadStopped);
    if (it->second.pipeline != nullptr) {
      auto image_topic = std::dynamic_pointer_cast<Input::ImageTopic>(it->second.pipeline->getInputDevice());
      if (image_topic != nullptr) {
        image_topic->stop();
      }
    }
  }
}

void PipelineManager::joinAll()
{
  for (auto it = pipelines_.begin(); it != pipelines_.end(); ++it) {
    if (it->second.thread != nullptr && it->second.thread->joinable()) {
      it->second.thread->join();
      it->second.thread.reset();
    }
  }
}
