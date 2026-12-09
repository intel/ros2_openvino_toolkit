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
 * @brief A header file with declaration for ImageTopic class
 * @file image_topic.h
 */

#ifndef OPENVINO_WRAPPER_LIB__INPUTS__IMAGE_TOPIC_HPP_
#define OPENVINO_WRAPPER_LIB__INPUTS__IMAGE_TOPIC_HPP_

#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include "openvino_wrapper_lib/inputs/base_input.hpp"

namespace Input
{
/**
 * @class ImageTopic
 * @brief Class for receiving a camera image topic as input.
 */
class ImageTopic : public BaseInputDevice
{
public:
  ImageTopic(rclcpp::Node::SharedPtr node = nullptr, const std::string& topic_name = "");
  ~ImageTopic() override;
  bool initialize() override;
  bool initialize(size_t width, size_t height) override;
  bool read(cv::Mat* frame) override;
  void stop();

private:
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  cv::Mat image_;
  bool has_new_frame_ = false;
  bool stopped_ = false;
  std::mutex image_mutex_;
  std::condition_variable image_cv_;
  std::string topic_name_;
  rclcpp::Node::SharedPtr node_ = nullptr;

  void cb(const sensor_msgs::msg::Image::SharedPtr image_msg);
};
}  // namespace Input

#endif  // OPENVINO_WRAPPER_LIB__INPUTS__IMAGE_TOPIC_HPP_
