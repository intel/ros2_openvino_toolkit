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
 * @brief Standard ROS 2 vision_msgs output adapter.
 * @file vision_msgs_output.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__OUTPUTS__VISION_MSGS_OUTPUT_HPP_
#define OPENVINO_WRAPPER_LIB__OUTPUTS__VISION_MSGS_OUTPUT_HPP_

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/classification.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "openvino_wrapper_lib/outputs/base_output.hpp"

namespace Outputs
{
/**
 * @class VisionMsgsOutput
 * @brief Publishes inference results using standard ROS 2 vision_msgs interfaces
 * (Detection2DArray for object/face/OBB detection, Classification for image classification).
 * Publishers are created lazily on first output.
 */
class VisionMsgsOutput : public BaseOutput
{
public:
  explicit VisionMsgsOutput(const std::string& output_name, const rclcpp::Node::SharedPtr& node = nullptr);

  void accept(const std::vector<openvino_wrapper_lib::ObjectDetectionResult>& results) override;
  void accept(const std::vector<openvino_wrapper_lib::FaceDetectionResult>& results) override;
  void accept(const std::vector<openvino_wrapper_lib::OrientedObjectDetectionResult>& results) override;
  void accept(const std::vector<openvino_wrapper_lib::ImageClassificationResult>& results) override;
  void handleOutput() override;

private:
  template <typename MsgT>
  void ensurePublisher(typename rclcpp::Publisher<MsgT>::SharedPtr& pub, const std::string& suffix)
  {
    if (pub == nullptr) {
      pub = node_->create_publisher<MsgT>("/openvino_toolkit/" + output_name_ + "/" + suffix, 16);
    }
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_detections_;
  std::shared_ptr<vision_msgs::msg::Detection2DArray> detections_msg_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_faces_;
  std::shared_ptr<vision_msgs::msg::Detection2DArray> faces_msg_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub_oriented_;
  std::shared_ptr<vision_msgs::msg::Detection2DArray> oriented_msg_;
  rclcpp::Publisher<vision_msgs::msg::Classification>::SharedPtr pub_classification_;
  std::shared_ptr<vision_msgs::msg::Classification> classification_msg_;
};
}  // namespace Outputs

#endif  // OPENVINO_WRAPPER_LIB__OUTPUTS__VISION_MSGS_OUTPUT_HPP_
