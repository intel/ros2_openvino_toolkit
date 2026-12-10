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
 * @brief A header file with declaration for BaseModel Class
 * @file base_model.h
 */

#ifndef OPENVINO_WRAPPER_LIB__MODELS__BASE_MODEL_HPP_
#define OPENVINO_WRAPPER_LIB__MODELS__BASE_MODEL_HPP_

#include <opencv2/opencv.hpp>

#include <vector>
#include <memory>
#include <string>
#include <map>
#include <iostream>
#include <fstream>

#include <openvino/openvino.hpp>
#include <openvino_param_lib/param_manager.hpp>
#include "openvino_wrapper_lib/slog.hpp"
#include "openvino_wrapper_lib/models/attributes/base_attribute.hpp"

namespace Engines
{
class Engine;
}

namespace openvino_wrapper_lib
{
class ObjectDetectionResult;
}

namespace Models
{
/**
 * @class BaseModel
 * @brief This class represents the network given by .xml and .bin file
 */
class BaseModel : public ModelAttribute
{
public:
  using Ptr = std::shared_ptr<BaseModel>;
  /**
   * @brief Initialize the class with given .xml, .bin and .labels file. It will
   * also check whether the number of input and output are fit.
   * @param[in] model_loc The location of model' s .xml file
   * (model' s bin file should be the same as .xml file except for extension)
   * @param[in] input_num The number of input the network should have.
   * @param[in] output_num The number of output the network should have.
   * @param[in] batch_size The number of batch size (default: 1) the network should have.
   * @return Whether the input device is successfully turned on.
   */
  BaseModel(const std::string& label_loc, const std::string& model_loc, int batch_size = 1);

  /**
   * @brief Initialize the class with given external parameters. It requires some items should
   * be set, such as: [label path, model path, batch size]
   * @param[in] config the configuration structure to be set to the model class.
   */
  BaseModel(const Params::ParamManager::InferenceRawData& config);

  /**
   * @brief Get the maximum batch size of the model.
   * @return The maximum batch size of the model.
   */
  inline int getMaxBatchSize() const
  {
    return max_batch_size_;
  }
  inline void setMaxBatchSize(int max_batch_size)
  {
    max_batch_size_ = max_batch_size;
  }

  virtual bool enqueue(const std::shared_ptr<Engines::Engine>& engine, const cv::Mat& frame,
                       const cv::Rect& input_frame_loc)
  {
    return true;
  }
  /**
   * @brief Initialize the model using a shared ov::Core instance. During the process the class
   * will check the network input, output size, check layer property and set layer property.
   */
  void modelInit(ov::Core& core);
  /**
   * @brief Initialize the model using a shared default ov::Core instance.
   */
  void modelInit();
  /**
   * @brief Get the name of the model.
   * @return The name of the model.
   */
  virtual const std::string getModelCategory() const = 0;
  inline ModelAttr getAttribute()
  {
    return attr_;
  }

  inline std::shared_ptr<ov::Model> getModel() const
  {
    return model_;
  }

  /**
   * @brief Adapt the model to the requested device before compilation. For the NPU, TopK and the
   * operations after it are assigned to the CPU.
   * @return The device to compile the model on.
   */
  virtual std::string prepareForDevice(const std::string& device);

  /**
   * @brief Get the part of an output map that covers the frame, which excludes the padding added
   * to the frame when the input shape ratio is kept.
   * @param[in] output_size The size of the output map.
   */
  cv::Rect getFrameAreaInOutput(const cv::Size& output_size) const;

protected:
  // Keep the ModelAttribute overload visible next to the one declared below.
  using ModelAttribute::updateLayerProperty;
  /**
   * New interface to check and update Layer Property
   * @brief Set the layer property (layer layout, layer precision, etc.).
   * @param[in] network_reader The reader of the network to be set.
   */
  virtual bool updateLayerProperty(std::shared_ptr<ov::Model>& network_reader) = 0;

  virtual bool matToBlob(const cv::Mat& orig_image, const cv::Rect&, float scale_factor, int batch_index,
                         const std::shared_ptr<Engines::Engine>& engine);

  cv::Mat extendFrameToInputRatio(const cv::Mat);
  std::shared_ptr<ov::Model> model_;
  void setFrameSize(const int& w, const int& h)
  {
    frame_size_.width = w;
    frame_size_.height = h;
  }
  cv::Size getFrameSize()
  {
    return frame_size_;
  }

  inline void setFrameResizeeRatioWidth(const float r)
  {
    frame_resize_ratio_width_ = r;
  }

  inline void setFrameResizeeRatioHeight(const float r)
  {
    frame_resize_ratio_height_ = r;
  }

  inline float getFrameResizeRatioWidth() const
  {
    return frame_resize_ratio_width_;
  }

  inline float getFrameResizeRatioHeight() const
  {
    return frame_resize_ratio_height_;
  }

  inline void setKeepInputShapeRatio(bool keep)
  {
    keep_input_shape_ratio_ = keep;
  }

  inline bool isKeepInputRatio() const
  {
    return keep_input_shape_ratio_;
  }

  inline void setExpectedFrameSize(cv::Size expect)
  {
    expected_frame_size_ = expect;
  }

  inline cv::Size getExpectedFrameSize() const
  {
    return expected_frame_size_;
  }

protected:
  // config_ archives the model configuration from external YAML file
  Params::ParamManager::InferenceRawData config_;

private:
  int max_batch_size_;
  std::string model_loc_;
  std::string label_loc_;

  // Information about Input Data
  cv::Size frame_size_;
  cv::Size expected_frame_size_{ 224, 224 };
  float frame_resize_ratio_width_ = 1.0;
  float frame_resize_ratio_height_ = 1.0;
  bool keep_input_shape_ratio_ = false;
};

class ObjectDetectionModel : public BaseModel
{
public:
  ObjectDetectionModel(const std::string& label_loc, const std::string& model_loc, int batch_size = 1);
  virtual bool fetchResults(const std::shared_ptr<Engines::Engine>& engine,
                            std::vector<openvino_wrapper_lib::ObjectDetectionResult>& result,
                            const float& confidence_thresh = 0.3, const bool& enable_roi_constraint = false) = 0;
};

}  // namespace Models

#endif  // OPENVINO_WRAPPER_LIB__MODELS__BASE_MODEL_HPP_
