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

/**
 * @brief Implementation of the TextRecognition class
 * @file text_recognition.cpp
 */
#include <algorithm>
#include <memory>
#include <string>
#include <vector>
#include "openvino_wrapper_lib/inferences/text_recognition.hpp"
#include "openvino_wrapper_lib/outputs/base_output.hpp"
#include "openvino_wrapper_lib/slog.hpp"

namespace
{
cv::Rect boundingRect(const Models::TextPolygon& polygon)
{
  float left = polygon[0].x, top = polygon[0].y, right = left, bottom = top;
  for (const auto& corner : polygon) {
    left = std::min(left, corner.x);
    top = std::min(top, corner.y);
    right = std::max(right, corner.x);
    bottom = std::max(bottom, corner.y);
  }
  const cv::Point top_left(cvFloor(left), cvFloor(top));
  return cv::Rect(top_left, cv::Point(cvCeil(right), cvCeil(bottom)));
}

// Straighten a (rotated) line into an upright image, like get_rotate_crop_image of PaddleOCR.
cv::Mat cropLine(const cv::Mat& image, const Models::TextPolygon& polygon)
{
  const int width =
      std::max(1, static_cast<int>(std::max(cv::norm(polygon[0] - polygon[1]), cv::norm(polygon[3] - polygon[2]))));
  const int height =
      std::max(1, static_cast<int>(std::max(cv::norm(polygon[0] - polygon[3]), cv::norm(polygon[1] - polygon[2]))));
  const cv::Point2f target[4] = { { 0, 0 },
                                  { static_cast<float>(width), 0 },
                                  { static_cast<float>(width), static_cast<float>(height) },
                                  { 0, static_cast<float>(height) } };
  cv::Mat line;
  cv::warpPerspective(image, line, cv::getPerspectiveTransform(polygon.data(), target), cv::Size(width, height),
                      cv::INTER_CUBIC, cv::BORDER_REPLICATE);
  // Vertical text is read from bottom to top.
  if (height >= 1.5 * width) {
    cv::rotate(line, line, cv::ROTATE_90_COUNTERCLOCKWISE);
  }
  return line;
}
}  // namespace

openvino_wrapper_lib::TextRecognitionResult::TextRecognitionResult(const Models::TextPolygon& polygon,
                                                                   const cv::Rect& source_region,
                                                                   const std::string& text, float confidence)
  : Result(boundingRect(polygon))
  , polygon_(polygon)
  , source_region_(source_region)
  , text_(text)
  , confidence_(confidence)
{
}

openvino_wrapper_lib::TextRecognition::TextRecognition(double confidence_thresh) : confidence_thresh_(confidence_thresh)
{
}

openvino_wrapper_lib::TextRecognition::~TextRecognition() = default;

void openvino_wrapper_lib::TextRecognition::loadNetwork(std::shared_ptr<Models::TextRecognitionModel> network)
{
  valid_model_ = network;
  setMaxBatchSize(network->getMaxBatchSize());
}

void openvino_wrapper_lib::TextRecognition::loadDetection(std::shared_ptr<Models::TextDetectionModel> network,
                                                          std::shared_ptr<Engines::Engine> engine)
{
  detection_model_ = network;
  detection_engine_ = engine;
}

void openvino_wrapper_lib::TextRecognition::setRegions(const std::vector<cv::Rect>& regions)
{
  regions_ = regions;
}

bool openvino_wrapper_lib::TextRecognition::enqueue(const cv::Mat& frame, const cv::Rect& input_frame_loc)
{
  if (valid_model_ == nullptr || getEngine() == nullptr) {
    throw std::logic_error("Model or Engine is not set correctly!");
  }
  if (enqueued_frames_ == 0) {
    lines_.clear();
  }
  if (enqueued_frames_ >= max_batch_size_) {
    slog::warn << "Number of " << getName() << " inputs more than maximum(" << max_batch_size_
               << ") processed by inference" << slog::endl;
    return false;
  }

  // The pipeline passes regions of upstream detections clipped to the frame.
  const cv::Point offset(std::max(0, input_frame_loc.x), std::max(0, input_frame_loc.y));
  if (regions_.empty()) {
    addLines(frame, offset);
  } else {
    for (const auto& region : regions_) {
      const cv::Rect area = region & cv::Rect(0, 0, frame.cols, frame.rows);
      if (!area.empty()) {
        addLines(frame(area), offset + area.tl());
      }
    }
    regions_.clear();
  }
  enqueued_frames_ += 1;
  return true;
}

void openvino_wrapper_lib::TextRecognition::addLines(const cv::Mat& image, const cv::Point& offset)
{
  const cv::Rect source_region(offset, image.size());
  const cv::Point2f shift(offset);
  if (detection_model_ == nullptr) {
    Models::TextPolygon polygon = { cv::Point2f(0, 0), cv::Point2f(image.cols, 0), cv::Point2f(image.cols, image.rows),
                                    cv::Point2f(0, image.rows) };
    for (auto& corner : polygon) {
      corner += shift;
    }
    lines_.push_back({ image, polygon, source_region });
    return;
  }
  for (auto polygon : detection_model_->detect(detection_engine_, image)) {
    cv::Mat line = cropLine(image, polygon);
    for (auto& corner : polygon) {
      corner += shift;
    }
    lines_.push_back({ line, polygon, source_region });
  }
}

bool openvino_wrapper_lib::TextRecognition::submitRequest()
{
  if (!enqueued_frames_) {
    return false;
  }
  results_.clear();
  // All lines but the last are read here; the last one runs asynchronously and completes the request.
  for (size_t i = 0; i + 1 < lines_.size(); i++) {
    valid_model_->setInput(getEngine(), lines_[i].image);
    getEngine()->getRequest().infer();
    addResult(lines_[i]);
  }
  valid_model_->setInput(getEngine(), lines_.empty() ? cv::Mat() : lines_.back().image);
  return BaseInference::submitRequest();
}

bool openvino_wrapper_lib::TextRecognition::fetchResults()
{
  if (!BaseInference::fetchResults()) {
    return false;
  }
  if (!lines_.empty()) {
    addResult(lines_.back());
  }
  return true;
}

void openvino_wrapper_lib::TextRecognition::addResult(const Line& line)
{
  const auto [text, confidence] = valid_model_->decode(getEngine());
  if (!text.empty() && confidence >= confidence_thresh_) {
    results_.emplace_back(line.polygon, line.source_region, text, confidence);
  }
}

int openvino_wrapper_lib::TextRecognition::getResultsLength() const
{
  return static_cast<int>(results_.size());
}

const openvino_wrapper_lib::Result* openvino_wrapper_lib::TextRecognition::getLocationResult(int idx) const
{
  return &(results_[idx]);
}

const std::string openvino_wrapper_lib::TextRecognition::getName() const
{
  return valid_model_->getModelCategory();
}

void openvino_wrapper_lib::TextRecognition::observeOutput(const std::shared_ptr<Outputs::BaseOutput>& output)
{
  if (output != nullptr) {
    output->accept(results_);
  }
}

const std::vector<cv::Rect>
openvino_wrapper_lib::TextRecognition::getFilteredROIs(const std::string filter_conditions) const
{
  if (!filter_conditions.empty()) {
    slog::err << getName() << " does not support filtering now! "
              << "Filter conditions: " << filter_conditions << slog::endl;
  }
  std::vector<cv::Rect> filtered_rois;
  for (const auto& res : results_) {
    filtered_rois.push_back(res.getLocation());
  }
  return filtered_rois;
}
