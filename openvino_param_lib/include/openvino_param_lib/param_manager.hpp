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
 * @brief A header file with declaration for parameter management
 * @file param_manager.hpp
 */
#ifndef OPENVINO_PARAM_LIB__PARAM_MANAGER_HPP_
#define OPENVINO_PARAM_LIB__PARAM_MANAGER_HPP_

#include <yaml-cpp/yaml.h>
#include <map>
#include <string>
#include <vector>

namespace Params
{
/**
 * @class ParamManager
 * @brief This class implements yaml-based parameter management.
 *
 * The common usage step:
 *   1. parse a yaml file and generate parameters into ParamManager getInstance
 *      Params::ParamManager::getInstance().parse(FLAGS_config);
 *   2. Get any specific parameter from ParamManager getInstance
 *      auto common = Params::ParamManager::getInstance().getCommon();
 *      std::string topic = common.camera_topic;
 *      < further ops >
 */
class ParamManager
{
public:
  ParamManager() = default;
  ParamManager(const ParamManager&) = default;
  ParamManager& operator=(const ParamManager&) = default;
  ParamManager(ParamManager&&) = default;
  ParamManager& operator=(ParamManager&&) = default;

  /**
   * @brief Get the singleton instance of ParamManager class.
   * The instance will be created when first call.
   * @return The reference of paramManager class.
   */
  static ParamManager& getInstance()
  {
    static ParamManager manager_;
    return manager_;
  }

  /**
   * @brief Dump all parameters into slog out.
   * @return None.
   */
  void print() const;

  struct InferenceRawData
  {
    std::string name;
    std::string engine;
    std::string model;
    std::string detection_model;  // text detection model of TextRecognition, empty reads each input as one line
    std::string model_type;
    std::string label;
    int batch = 1;
    float confidence_threshold = 0.5;
    bool enable_roi_constraint = false;
    float nms_threshold = 0.45;
    std::string cache_dir;
    std::map<std::string, std::string> ov_properties;
  };

  struct FilterRawData
  {
    std::string input;
    std::string output;
    std::string filter_conditions;
  };

  struct PipelineRawData
  {
    std::string name;
    std::vector<InferenceRawData> infers;
    std::vector<std::string> inputs;
    std::vector<std::string> outputs;
    std::multimap<std::string, std::string> connects;
    std::string input_meta;
    std::vector<FilterRawData> filters;
  };

  struct CommonRawData
  {
    bool enable_performance_count = false;
    std::string camera_topic;
    std::string cache_dir;
    std::map<std::string, std::string> ov_properties;
  };

  /**
   * @brief Parse the give YAML file and generate parameters in ParamManager
   * instance
   * @param[in] path The absolute path of the YAML file which is to be parsed.
   * @return None.
   */
  void parse(std::string path);

  /**
   * @brief Retrieve pipeline names.
   * @return A list of string storing pipelines' names.
   */
  std::vector<std::string> getPipelineNames() const;

  /**
   * @brief Retrieve pipeline parameters.
   * @return A list of struct PipelineRawData storing all pipeline parameters.
   */
  std::vector<PipelineRawData> getPipelines() const
  {
    return pipelines_;
  }

  /**
   * @brief Retrieve the specific pipeline parameters by the given pipeline
   * name.
   * @param[in] name: the name of the pipeline to be retrieved.
   * @return The pipeline parameters, or throw a logic error.
   */
  PipelineRawData getPipeline(const std::string& name) const;

  /**
   * @brief Retrieve common parameters.
   * @return struct CommonRawData storing all common parameters.
   */
  CommonRawData getCommon() const
  {
    return common_;
  }

private:
  std::vector<PipelineRawData> pipelines_;
  CommonRawData common_;
};

}  // namespace Params
#endif  // OPENVINO_PARAM_LIB__PARAM_MANAGER_HPP_
