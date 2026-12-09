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

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include "openvino_wrapper_lib/engines/engine.hpp"
#include "openvino_wrapper_lib/models/text_detection_model.hpp"
#include "openvino_wrapper_lib/models/text_recognition_model.hpp"

namespace
{
// RecResizeImg of the PP-OCRv6 inference.yml: lines are padded to at least this width.
const int kMinWidth = 320;
// Largest width of the dynamic shapes in the PP-OCRv6 inference.yml.
const int kMaxWidth = 3200;
// Width for devices with static shapes, longer lines are squeezed into it.
const int kStaticWidth = 480;
}  // namespace

Models::TextRecognitionModel::TextRecognitionModel(const std::string& label_loc, const std::string& model_loc,
                                                   int max_batch_size)
  : BaseModel(label_loc, model_loc, max_batch_size)
{
}

const std::string Models::TextRecognitionModel::getModelCategory() const
{
  return "Text Recognition";
}

bool Models::TextRecognitionModel::updateLayerProperty(std::shared_ptr<ov::Model>& model)
{
  BaseModel::updateLayerProperty(model);
  const ov::PartialShape input_shape = model->input().get_partial_shape();
  const ov::PartialShape output_shape = model->output().get_partial_shape();
  if (input_shape.rank() != 4 || input_shape[1] != 3 || !input_shape[2].is_static() || output_shape.rank() != 3 ||
      !output_shape[2].is_static()) {
    throw std::logic_error("Text recognition needs a CTC model with input [N, 3, H, W] and output [N, T, C], but " +
                           getModelName() + " has " + input_shape.to_string() + " and " + output_shape.to_string());
  }
  const size_t classes = output_shape[2].get_length();
  const size_t characters = getLabels().size();
  if (classes != characters + 1 && classes != characters + 2) {
    throw std::logic_error("The " + std::to_string(characters) + " characters of the label file do not match the " +
                           std::to_string(classes) + " classes of " + getModelName() +
                           ", use the label file exported with the model.");
  }
  setInputHeight(input_shape[2].get_length());
  model->reshape(ov::PartialShape{ 1, 3, getInputHeight(), ov::Dimension::dynamic() });
  return true;
}

std::string Models::TextRecognitionModel::prepareForDevice(const std::string& device)
{
  if (device.rfind("CPU", 0) != 0) {
    static_width_ = kStaticWidth;
    model_->reshape(ov::PartialShape{ 1, 3, getInputHeight(), static_width_ });
    slog::info << getModelCategory() << " uses the static input width " << static_width_ << " on " << device
               << slog::endl;
  }
  return BaseModel::prepareForDevice(device);
}

void Models::TextRecognitionModel::setInput(const std::shared_ptr<Engines::Engine>& engine, const cv::Mat& line)
{
  const int height = getInputHeight();
  const int input_width = static_width_ > 0 ? static_width_ : kMinWidth;
  int width = input_width;
  if (!line.empty()) {
    const double ratio = static_cast<double>(line.cols) / line.rows;
    width = std::clamp(static_cast<int>(std::ceil(height * ratio)), 1, static_width_ > 0 ? static_width_ : kMaxWidth);
  }

  // Normalized to [-1, 1], padded on the right with 0.
  cv::Mat input = cv::Mat::zeros(height, std::max(input_width, width), CV_32FC3);
  if (!line.empty()) {
    cv::Mat resized;
    cv::resize(line, resized, cv::Size(width, height));
    cv::Mat line_area = input(cv::Rect(0, 0, width, height));
    resized.convertTo(line_area, CV_32FC3, 1.0 / 127.5, -1.0);
  }
  engine->getRequest().set_input_tensor(toPlanarTensor(input));
}

std::pair<std::string, float> Models::TextRecognitionModel::decode(const std::shared_ptr<Engines::Engine>& engine)
{
  const ov::Tensor output = engine->getRequest().get_output_tensor();
  const ov::Shape shape = output.get_shape();
  const size_t steps = shape[1];
  const size_t classes = shape[2];
  const float* probabilities = output.data<const float>();
  const auto& characters = getLabels();

  std::string text;
  float probability_sum = 0;
  size_t count = 0;
  size_t previous = 0;
  for (size_t t = 0; t < steps; t++) {
    const float* step = probabilities + t * classes;
    const size_t best = std::max_element(step, step + classes) - step;
    if (best != 0 && best != previous) {
      text += best <= characters.size() ? characters[best - 1] : " ";
      probability_sum += step[best];
      count++;
    }
    previous = best;
  }
  return { text, count > 0 ? probability_sum / count : 0.f };
}
