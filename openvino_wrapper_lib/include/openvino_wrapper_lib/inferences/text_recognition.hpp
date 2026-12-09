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
 * @brief A header file with declaration for TextRecognition Class
 * @file text_recognition.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__INFERENCES__TEXT_RECOGNITION_HPP_
#define OPENVINO_WRAPPER_LIB__INFERENCES__TEXT_RECOGNITION_HPP_
#include <memory>
#include <string>
#include <vector>
#include "openvino_wrapper_lib/inferences/base_inference.hpp"
#include "openvino_wrapper_lib/models/text_detection_model.hpp"
#include "openvino_wrapper_lib/models/text_recognition_model.hpp"

namespace openvino_wrapper_lib
{
/**
 * @class TextRecognitionResult
 * @brief One recognized text line. The location is the upright rectangle around the line.
 */
class TextRecognitionResult : public Result
{
public:
  TextRecognitionResult(const Models::TextPolygon& polygon, const cv::Rect& source_region, const std::string& text,
                        float confidence);
  inline const std::string& getText() const
  {
    return text_;
  }
  inline float getConfidence() const
  {
    return confidence_;
  }
  /**
   * @brief Get the corners of the line in frame coordinates: top-left, top-right, bottom-right, bottom-left.
   */
  inline const Models::TextPolygon& getPolygon() const
  {
    return polygon_;
  }
  /**
   * @brief Get the region the line was found in: the box of the upstream detection, the requested
   * region or the whole frame.
   */
  inline const cv::Rect& getSourceRegion() const
  {
    return source_region_;
  }

private:
  Models::TextPolygon polygon_;
  cv::Rect source_region_;
  std::string text_;
  float confidence_;
};

/**
 * @class TextRecognition
 * @brief Optical character recognition: finds the text lines of each enqueued image with the text
 * detection model and reads them with the text recognition model. Without a detection model each
 * enqueued image is read as one text line, e.g. the boxes of an upstream detector.
 * Up to the batch size of images (e.g. detector boxes) are handled per request.
 */
class TextRecognition : public BaseInference
{
public:
  using Result = openvino_wrapper_lib::TextRecognitionResult;
  explicit TextRecognition(double confidence_thresh);
  ~TextRecognition() override;
  /**
   * @brief Load the text recognition model, which runs on the engine of this inference.
   */
  void loadNetwork(std::shared_ptr<Models::TextRecognitionModel> network);
  /**
   * @brief Load the optional text detection model and its engine.
   */
  void loadDetection(std::shared_ptr<Models::TextDetectionModel> network, std::shared_ptr<Engines::Engine> engine);
  /**
   * @brief Read only these regions of the next enqueued frame, e.g. regions given in a service request.
   * @param[in] regions Regions in coordinates of the frame, an empty list reads the whole frame.
   */
  void setRegions(const std::vector<cv::Rect>& regions);
  /**
   * @brief Find the text lines of a frame, which are read by the next request.
   * @param[in] frame The frame or a region of it.
   * @param[in] input_frame_loc The location of the frame in the frame of the input device.
   * @return Whether this operation is successful.
   */
  bool enqueue(const cv::Mat& frame, const cv::Rect& input_frame_loc) override;
  /**
   * @brief Read the text lines found since the last request.
   * @return Whether this operation is successful.
   */
  bool submitRequest() override;
  bool fetchResults() override;
  int getResultsLength() const override;
  const openvino_wrapper_lib::Result* getLocationResult(int idx) const override;
  void observeOutput(const std::shared_ptr<Outputs::BaseOutput>& output) override;
  const std::string getName() const override;
  const std::vector<cv::Rect> getFilteredROIs(const std::string filter_conditions) const override;

private:
  struct Line
  {
    cv::Mat image;  // upright crop of the line
    Models::TextPolygon polygon;
    cv::Rect source_region;
  };
  void addLines(const cv::Mat& image, const cv::Point& offset);
  void addResult(const Line& line);

  std::shared_ptr<Models::TextRecognitionModel> valid_model_;
  std::shared_ptr<Models::TextDetectionModel> detection_model_;
  std::shared_ptr<Engines::Engine> detection_engine_;
  std::vector<cv::Rect> regions_;
  std::vector<Line> lines_;
  std::vector<Result> results_;
  double confidence_thresh_ = 0;
};
}  // namespace openvino_wrapper_lib
#endif  // OPENVINO_WRAPPER_LIB__INFERENCES__TEXT_RECOGNITION_HPP_
