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
 * @file pipeline_manager.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__PIPELINE_MANAGER_HPP_
#define OPENVINO_WRAPPER_LIB__PIPELINE_MANAGER_HPP_

#include <openvino_param_lib/param_manager.hpp>
#include <atomic>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>
#include "openvino_wrapper_lib/pipeline.hpp"
#include "openvino_wrapper_lib/engines/engine_manager.hpp"

/**
 * @class PipelineManager
 * @brief This class manages the lifecycles of pipelines and extensible component factories.
 */
class PipelineManager
{
public:
  PipelineManager();
  ~PipelineManager();
  PipelineManager(const PipelineManager&) = delete;
  PipelineManager& operator=(const PipelineManager&) = delete;

  /**
   * @brief Get the singleton instance of PipelineManager class.
   * The instance will be created when first call.
   * @return The reference of PipelineManager instance.
   */
  static PipelineManager& getInstance()
  {
    static PipelineManager manager_;
    return manager_;
  }

  std::shared_ptr<Pipeline> createPipeline(const Params::ParamManager::PipelineRawData& params,
                                           rclcpp::Node::SharedPtr node = nullptr,
                                           const Params::ParamManager::CommonRawData* common = nullptr);

  void runAll();
  void stopAll();
  void joinAll();

  enum PipelineState
  {
    PipelineState_ThreadNotCreated = 0,
    PipelineState_ThreadStopped = 1,
    PipelineState_ThreadRunning = 2,
    PipelineState_ThreadPasued = 3,
    PipelineState_Error = 4
  };
  struct PipelineData
  {
    Params::ParamManager::PipelineRawData params;
    std::shared_ptr<Pipeline> pipeline;
    rclcpp::Node::SharedPtr parent_node = nullptr;
    std::vector<std::shared_ptr<rclcpp::Node>> spin_nodes;
    std::shared_ptr<std::thread> thread;
    std::atomic<PipelineState> state{ PipelineState_ThreadNotCreated };

    PipelineData() = default;
    PipelineData(const PipelineData& other)
      : params(other.params)
      , pipeline(other.pipeline)
      , parent_node(other.parent_node)
      , spin_nodes(other.spin_nodes)
      , thread(other.thread)
      , state(other.state.load())
    {
    }
    PipelineData& operator=(const PipelineData& other)
    {
      if (this != &other) {
        params = other.params;
        pipeline = other.pipeline;
        parent_node = other.parent_node;
        spin_nodes = other.spin_nodes;
        thread = other.thread;
        state.store(other.state.load());
      }
      return *this;
    }
  };

  std::map<std::string, PipelineData> getPipelines()
  {
    return pipelines_;
  }

  std::map<std::string, PipelineData>* getPipelinesPtr()
  {
    return &pipelines_;
  }

  Engines::EngineManager& getEngineManager()
  {
    return engine_manager_;
  }

  using InputFactory = std::function<std::shared_ptr<Input::BaseInputDevice>(const PipelineData&)>;
  using OutputFactory = std::function<std::shared_ptr<Outputs::BaseOutput>(const PipelineData&)>;
  using InferenceFactory = std::function<std::shared_ptr<openvino_wrapper_lib::BaseInference>(
      const Params::ParamManager::InferenceRawData&, Engines::EngineManager&,
      const Params::ParamManager::CommonRawData&)>;

  void registerInputFactory(const std::string& type, InputFactory factory);
  void registerOutputFactory(const std::string& type, OutputFactory factory);
  void registerInferenceFactory(const std::string& type, InferenceFactory factory);
  bool hasInputFactory(const std::string& type) const;
  bool hasOutputFactory(const std::string& type) const;
  bool hasInferenceFactory(const std::string& type) const;

private:
  void registerBuiltins();
  void threadPipeline(const std::string& name);
  std::shared_ptr<Engines::Engine> createEngineForInference(const Params::ParamManager::InferenceRawData& infer,
                                                            const std::shared_ptr<Models::BaseModel>& model,
                                                            const Params::ParamManager::CommonRawData& common);
  std::map<std::string, std::shared_ptr<Input::BaseInputDevice>> parseInputDevice(const PipelineData& params);
  std::map<std::string, std::shared_ptr<Outputs::BaseOutput>> parseOutput(const PipelineData& pdata);
  std::map<std::string, std::shared_ptr<openvino_wrapper_lib::BaseInference>> parseInference(
      const Params::ParamManager::PipelineRawData& params, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createFaceDetection(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createAgeGenderRecognition(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createEmotionRecognition(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createHeadPoseEstimation(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createObjectDetection(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createObjectSegmentation(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createObjectSegmentationInstance(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createPersonReidentification(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createPersonAttribsDetection(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createVehicleAttribsDetection(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createLicensePlateDetection(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createTextRecognition(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  /**
   * @brief Create an inference of type InferenceT (a ModelInference) with a model of type ModelT.
   */
  template <typename InferenceT, typename ModelT>
  std::shared_ptr<openvino_wrapper_lib::BaseInference> createModelInference(
      const Params::ParamManager::InferenceRawData& infer, const Params::ParamManager::CommonRawData& common);
  std::map<std::string, PipelineData> pipelines_;
  Engines::EngineManager engine_manager_;
  mutable std::mutex registry_mutex_;
  std::map<std::string, InputFactory> input_factories_;
  std::map<std::string, OutputFactory> output_factories_;
  std::map<std::string, InferenceFactory> inference_factories_;
};

#endif  // OPENVINO_WRAPPER_LIB__PIPELINE_MANAGER_HPP_
