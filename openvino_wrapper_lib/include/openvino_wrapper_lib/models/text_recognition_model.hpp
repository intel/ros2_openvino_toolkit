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

#ifndef OPENVINO_WRAPPER_LIB__MODELS__TEXT_RECOGNITION_MODEL_HPP_
#define OPENVINO_WRAPPER_LIB__MODELS__TEXT_RECOGNITION_MODEL_HPP_
#include <memory>
#include <string>
#include <utility>
#include "openvino_wrapper_lib/models/base_model.hpp"

namespace Models
{
/**
 * @class TextRecognitionModel
 * @brief CTC text line recognition model of PaddleOCR, e.g. PP-OCRv6_small_rec.
 * Its input is a normalized BGR text line [1, 3, 48, W] and its output the character probabilities
 * [1, T, C]: class 0 is the CTC blank, classes 1 to N the characters of the label file and an
 * optional last class the space.
 * On the CPU the input width follows the line; other devices get a static width.
 */
class TextRecognitionModel : public BaseModel
{
public:
  /**
   * @param[in] label_loc The character list, one character per line.
   * @param[in] model_loc The model file.
   * @param[in] max_batch_size The number of images (e.g. detector boxes) handled per request.
   */
  TextRecognitionModel(const std::string& label_loc, const std::string& model_loc, int max_batch_size);

  /**
   * @brief Put a text line image into the input of the engine.
   */
  void setInput(const std::shared_ptr<Engines::Engine>& engine, const cv::Mat& line);
  /**
   * @brief Decode the output of the engine.
   * @return The text and its confidence, the mean probability of its characters.
   */
  std::pair<std::string, float> decode(const std::shared_ptr<Engines::Engine>& engine);

  std::string prepareForDevice(const std::string& device) override;
  const std::string getModelCategory() const override;

protected:
  bool updateLayerProperty(std::shared_ptr<ov::Model>& model) override;

private:
  int static_width_ = 0;  // input width for devices with static shapes, 0 for dynamic input
};
}  // namespace Models
#endif  // OPENVINO_WRAPPER_LIB__MODELS__TEXT_RECOGNITION_MODEL_HPP_
