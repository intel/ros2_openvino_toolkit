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
#include <vector>
#include "openvino_wrapper_lib/engines/engine.hpp"
#include "openvino_wrapper_lib/models/text_detection_model.hpp"

namespace
{
// Pre- and post-processing parameters of the PP-OCRv6 inference.yml.
const int kLimitSideLen = 960;
const float kBinaryThresh = 0.2f;
const float kBoxThresh = 0.45f;
const float kUnclipRatio = 1.4f;
const size_t kMaxCandidates = 3000;
const float kMinSize = 3.f;
const cv::Scalar kMean(0.485, 0.456, 0.406);
const cv::Scalar kStd(0.229, 0.224, 0.225);
// Lines whose tops differ less than this, in pixels, are on the same row of the reading order.
const float kSameRowDistance = 10.f;

// Order the corners as PaddleOCR does: the two left ones by y, then the two right ones by y.
Models::TextPolygon orderCorners(const cv::RotatedRect& box)
{
  cv::Point2f points[4];
  box.points(points);
  std::sort(points, points + 4, [](const cv::Point2f& a, const cv::Point2f& b) { return a.x < b.x; });
  const bool left_swapped = points[1].y < points[0].y;
  const bool right_swapped = points[3].y < points[2].y;
  const cv::Point2f& top_left = left_swapped ? points[1] : points[0];
  const cv::Point2f& bottom_left = left_swapped ? points[0] : points[1];
  const cv::Point2f& top_right = right_swapped ? points[3] : points[2];
  const cv::Point2f& bottom_right = right_swapped ? points[2] : points[3];
  return { top_left, top_right, bottom_right, bottom_left };
}

// Mean probability inside the box, which is in map coordinates.
float boxScore(const cv::Mat& map, const cv::RotatedRect& box)
{
  cv::Point2f corners[4];
  box.points(corners);
  std::vector<cv::Point> polygon;
  for (const auto& corner : corners) {
    polygon.emplace_back(cvRound(corner.x), cvRound(corner.y));
  }
  const cv::Rect area = cv::boundingRect(polygon) & cv::Rect(0, 0, map.cols, map.rows);
  if (area.empty()) {
    return 0.f;
  }
  for (auto& point : polygon) {
    point -= area.tl();
  }
  cv::Mat mask = cv::Mat::zeros(area.size(), CV_8U);
  cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{ polygon }, cv::Scalar(1));
  return static_cast<float>(cv::mean(map(area), mask)[0]);
}

void sortReadingOrder(std::vector<Models::TextPolygon>& lines)
{
  std::sort(lines.begin(), lines.end(), [](const Models::TextPolygon& a, const Models::TextPolygon& b) {
    return a[0].y < b[0].y || (a[0].y == b[0].y && a[0].x < b[0].x);
  });
  for (size_t i = 0; i + 1 < lines.size(); i++) {
    for (size_t j = i + 1; j > 0; j--) {
      if (std::abs(lines[j][0].y - lines[j - 1][0].y) < kSameRowDistance && lines[j][0].x < lines[j - 1][0].x) {
        std::swap(lines[j], lines[j - 1]);
      } else {
        break;
      }
    }
  }
}
}  // namespace

ov::Tensor Models::toPlanarTensor(const cv::Mat& image)
{
  ov::Tensor tensor(ov::element::f32, { 1, 3, static_cast<size_t>(image.rows), static_cast<size_t>(image.cols) });
  float* data = tensor.data<float>();
  const size_t plane_size = image.total();
  std::vector<cv::Mat> planes;
  for (size_t c = 0; c < 3; c++) {
    planes.emplace_back(image.rows, image.cols, CV_32F, data + c * plane_size);
  }
  cv::split(image, planes);
  return tensor;
}

Models::TextDetectionModel::TextDetectionModel(const std::string& model_loc) : BaseModel("", model_loc, 1)
{
}

const std::string Models::TextDetectionModel::getModelCategory() const
{
  return "Text Detection";
}

bool Models::TextDetectionModel::updateLayerProperty(std::shared_ptr<ov::Model>& model)
{
  BaseModel::updateLayerProperty(model);
  const ov::PartialShape input_shape = model->input().get_partial_shape();
  const ov::PartialShape output_shape = model->output().get_partial_shape();
  if (input_shape.rank() != 4 || input_shape[1] != 3 || output_shape.rank() != 4 || output_shape[1] != 1) {
    throw std::logic_error("Text detection needs a DB model with input [N, 3, H, W] and output [N, 1, H, W], but " +
                           getModelName() + " has " + input_shape.to_string() + " and " + output_shape.to_string());
  }
  model->reshape(ov::PartialShape{ 1, 3, ov::Dimension::dynamic(), ov::Dimension::dynamic() });
  return true;
}

std::string Models::TextDetectionModel::prepareForDevice(const std::string& device)
{
  if (device.rfind("CPU", 0) != 0) {
    static_side_ = kLimitSideLen;
    model_->reshape(ov::PartialShape{ 1, 3, static_side_, static_side_ });
    slog::info << getModelCategory() << " uses the static input " << static_side_ << "x" << static_side_ << " on "
               << device << slog::endl;
  }
  return BaseModel::prepareForDevice(device);
}

std::vector<Models::TextPolygon> Models::TextDetectionModel::detect(const std::shared_ptr<Engines::Engine>& engine,
                                                                    const cv::Mat& frame)
{
  std::vector<TextPolygon> lines;
  if (frame.empty()) {
    return lines;
  }

  // Resize to multiples of 32 with the longer side up to kLimitSideLen, or letterbox into the static input.
  cv::Mat input;
  cv::Size content;
  if (static_side_ > 0) {
    const double ratio = static_cast<double>(static_side_) / std::max(frame.cols, frame.rows);
    content = cv::Size(std::max(1, static_cast<int>(std::lround(frame.cols * ratio))),
                       std::max(1, static_cast<int>(std::lround(frame.rows * ratio))));
    input = cv::Mat::zeros(static_side_, static_side_, CV_8UC3);
    cv::Mat content_area = input(cv::Rect(cv::Point(0, 0), content));
    cv::resize(frame, content_area, content);
  } else {
    const double ratio = std::min(1.0, static_cast<double>(kLimitSideLen) / std::max(frame.cols, frame.rows));
    content = cv::Size(std::max(32, static_cast<int>(std::lround(frame.cols * ratio / 32)) * 32),
                       std::max(32, static_cast<int>(std::lround(frame.rows * ratio / 32)) * 32));
    cv::resize(frame, input, content);
  }
  const float scale_x = static_cast<float>(frame.cols) / content.width;
  const float scale_y = static_cast<float>(frame.rows) / content.height;

  cv::Mat normalized;
  input.convertTo(normalized, CV_32FC3, 1.0 / 255);
  normalized -= kMean;
  cv::divide(normalized, kStd, normalized);

  ov::InferRequest request = engine->getRequest();
  request.set_input_tensor(toPlanarTensor(normalized));
  request.infer();

  const ov::Tensor output = request.get_output_tensor();
  const ov::Shape shape = output.get_shape();
  const cv::Mat probability(static_cast<int>(shape[2]), static_cast<int>(shape[3]), CV_32F,
                            const_cast<float*>(output.data<const float>()));
  const cv::Mat map =
      probability(cv::Rect(cv::Point(0, 0), content) & cv::Rect(0, 0, probability.cols, probability.rows));

  cv::Mat bitmap = map > kBinaryThresh;
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(bitmap, contours, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);

  for (size_t i = 0; i < contours.size() && i < kMaxCandidates; i++) {
    cv::RotatedRect box = cv::minAreaRect(contours[i]);
    if (std::min(box.size.width, box.size.height) < kMinSize || boxScore(map, box) < kBoxThresh) {
      continue;
    }
    // Grow the shrunk text kernel back to the text: the offset of the DB unclip for a rectangle.
    const float area = box.size.area();
    const float perimeter = 2 * (box.size.width + box.size.height);
    const float distance = area * kUnclipRatio / perimeter;
    box.size.width += 2 * distance;
    box.size.height += 2 * distance;
    if (std::min(box.size.width, box.size.height) < kMinSize + 2) {
      continue;
    }
    TextPolygon line = orderCorners(box);
    for (auto& corner : line) {
      corner.x = std::clamp(corner.x * scale_x, 0.f, static_cast<float>(frame.cols));
      corner.y = std::clamp(corner.y * scale_y, 0.f, static_cast<float>(frame.rows));
    }
    lines.push_back(line);
  }
  sortReadingOrder(lines);
  return lines;
}
