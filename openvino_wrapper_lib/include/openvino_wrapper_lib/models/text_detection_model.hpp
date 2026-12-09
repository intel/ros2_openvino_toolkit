// Copyright (c) 2026 Intel Corporation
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

#ifndef OPENVINO_WRAPPER_LIB__MODELS__TEXT_DETECTION_MODEL_HPP_
#define OPENVINO_WRAPPER_LIB__MODELS__TEXT_DETECTION_MODEL_HPP_
#include <array>
#include <memory>
#include <string>
#include <vector>
#include "openvino_wrapper_lib/models/base_model.hpp"

namespace Models
{
/**
 * @brief Corners of a text line: top-left, top-right, bottom-right and bottom-left of the text.
 */
using TextPolygon = std::array<cv::Point2f, 4>;

/**
 * @brief Create the [1, 3, H, W] float input of a CV_32FC3 image.
 */
ov::Tensor toPlanarTensor(const cv::Mat& image);

/**
 * @class TextDetectionModel
 * @brief DB (differentiable binarization) text detection model of PaddleOCR, e.g. PP-OCRv6_small_det.
 * Its input is a normalized BGR image [1, 3, H, W] and its output the text probability map [1, 1, H, W].
 * On the CPU the input size follows the frame; other devices get a static square input.
 */
class TextDetectionModel : public BaseModel
{
public:
  explicit TextDetectionModel(const std::string& model_loc);

  /**
   * @brief Find the text lines of a frame. Runs a synchronous inference on the engine.
   * @return The text lines in frame coordinates, in reading order.
   */
  std::vector<TextPolygon> detect(const std::shared_ptr<Engines::Engine>& engine, const cv::Mat& frame);

  std::string prepareForDevice(const std::string& device) override;
  const std::string getModelCategory() const override;

protected:
  bool updateLayerProperty(std::shared_ptr<ov::Model>& model) override;

private:
  int static_side_ = 0;  // input side for devices with static shapes, 0 for dynamic input
};
}  // namespace Models
#endif  // OPENVINO_WRAPPER_LIB__MODELS__TEXT_DETECTION_MODEL_HPP_
