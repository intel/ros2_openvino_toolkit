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

#include "openvino_wrapper_lib/outputs/vision_msgs_output.hpp"

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "openvino_wrapper_lib/pipeline.hpp"

namespace Outputs
{
VisionMsgsOutput::VisionMsgsOutput(const std::string& output_name, const rclcpp::Node::SharedPtr& node)
  : BaseOutput(output_name)
{
  if (node != nullptr) {
    node_ = node;
  } else {
    node_ = rclcpp::Node::make_shared(output_name + "_vision_msgs_publisher");
  }
}

void VisionMsgsOutput::accept(const std::vector<openvino_wrapper_lib::ObjectDetectionResult>& results)
{
  detections_msg_ = std::make_shared<vision_msgs::msg::Detection2DArray>();
  for (const auto& r : results) {
    const auto loc = r.getLocation();
    vision_msgs::msg::Detection2D det;
    det.bbox.center.position.x = static_cast<double>(loc.x) + static_cast<double>(loc.width) * 0.5;
    det.bbox.center.position.y = static_cast<double>(loc.y) + static_cast<double>(loc.height) * 0.5;
    det.bbox.center.theta = 0.0;
    det.bbox.size_x = static_cast<double>(loc.width);
    det.bbox.size_y = static_cast<double>(loc.height);

    vision_msgs::msg::ObjectHypothesisWithPose hyp;
    hyp.hypothesis.class_id = r.getLabel();
    hyp.hypothesis.score = static_cast<double>(r.getConfidence());
    det.results.push_back(hyp);
    detections_msg_->detections.push_back(det);
  }
}

void VisionMsgsOutput::accept(const std::vector<openvino_wrapper_lib::FaceDetectionResult>& results)
{
  faces_msg_ = std::make_shared<vision_msgs::msg::Detection2DArray>();
  for (const auto& r : results) {
    const auto loc = r.getLocation();
    vision_msgs::msg::Detection2D det;
    det.bbox.center.position.x = static_cast<double>(loc.x) + static_cast<double>(loc.width) * 0.5;
    det.bbox.center.position.y = static_cast<double>(loc.y) + static_cast<double>(loc.height) * 0.5;
    det.bbox.center.theta = 0.0;
    det.bbox.size_x = static_cast<double>(loc.width);
    det.bbox.size_y = static_cast<double>(loc.height);

    vision_msgs::msg::ObjectHypothesisWithPose hyp;
    hyp.hypothesis.class_id = r.getLabel();
    hyp.hypothesis.score = static_cast<double>(r.getConfidence());
    det.results.push_back(hyp);
    faces_msg_->detections.push_back(det);
  }
}

void VisionMsgsOutput::accept(const std::vector<openvino_wrapper_lib::OrientedObjectDetectionResult>& results)
{
  oriented_msg_ = std::make_shared<vision_msgs::msg::Detection2DArray>();
  for (const auto& r : results) {
    const auto& box = r.getBox();
    vision_msgs::msg::Detection2D det;
    det.bbox.center.position.x = static_cast<double>(box.center.x);
    det.bbox.center.position.y = static_cast<double>(box.center.y);
    det.bbox.center.theta = static_cast<double>(box.angle) * M_PI / 180.0;
    det.bbox.size_x = static_cast<double>(box.size.width);
    det.bbox.size_y = static_cast<double>(box.size.height);

    vision_msgs::msg::ObjectHypothesisWithPose hyp;
    hyp.hypothesis.class_id = r.getLabel();
    hyp.hypothesis.score = static_cast<double>(r.getConfidence());
    det.results.push_back(hyp);
    oriented_msg_->detections.push_back(det);
  }
}

void VisionMsgsOutput::accept(const std::vector<openvino_wrapper_lib::ImageClassificationResult>& results)
{
  classification_msg_ = std::make_shared<vision_msgs::msg::Classification>();
  for (const auto& r : results) {
    vision_msgs::msg::ObjectHypothesis hyp;
    hyp.class_id = r.getLabel();
    hyp.score = static_cast<double>(r.getConfidence());
    classification_msg_->results.push_back(hyp);
  }
}

void VisionMsgsOutput::handleOutput()
{
  std_msgs::msg::Header header;
  if (getPipeline() != nullptr && getPipeline()->getInputDevice() != nullptr) {
    header = getPipeline()->getInputDevice()->getHeader();
  }

  if (detections_msg_ != nullptr) {
    ensurePublisher<vision_msgs::msg::Detection2DArray>(pub_detections_, "vision_detections");
    detections_msg_->header = header;
    for (auto& det : detections_msg_->detections) {
      det.header = header;
    }
    pub_detections_->publish(*detections_msg_);
    detections_msg_ = nullptr;
  }
  if (faces_msg_ != nullptr) {
    ensurePublisher<vision_msgs::msg::Detection2DArray>(pub_faces_, "vision_faces");
    faces_msg_->header = header;
    for (auto& det : faces_msg_->detections) {
      det.header = header;
    }
    pub_faces_->publish(*faces_msg_);
    faces_msg_ = nullptr;
  }
  if (oriented_msg_ != nullptr) {
    ensurePublisher<vision_msgs::msg::Detection2DArray>(pub_oriented_, "vision_oriented_detections");
    oriented_msg_->header = header;
    for (auto& det : oriented_msg_->detections) {
      det.header = header;
    }
    pub_oriented_->publish(*oriented_msg_);
    oriented_msg_ = nullptr;
  }
  if (classification_msg_ != nullptr) {
    ensurePublisher<vision_msgs::msg::Classification>(pub_classification_, "vision_classification");
    classification_msg_->header = header;
    pub_classification_->publish(*classification_msg_);
    classification_msg_ = nullptr;
  }
}
}  // namespace Outputs
