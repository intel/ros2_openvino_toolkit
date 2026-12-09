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
 * @brief Multi-modal input frame payload passed through a Pipeline.
 * @file frame_packet.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__FRAME_PACKET_HPP_
#define OPENVINO_WRAPPER_LIB__FRAME_PACKET_HPP_

#include <any>
#include <map>
#include <string>

#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <std_msgs/msg/header.hpp>

namespace openvino_wrapper_lib
{
/**
 * @struct FramePacket
 * @brief Extensible input payload for a Pipeline tick.
 *
 * Existing single-image inputs populate `color` and `header`. Multi-modal inputs
 * (e.g. RGB-D cameras, stereo, point clouds, or pre-packed OpenVINO tensors) can
 * populate `depth`, named `images`, named `tensors`, and typed `metadata` (such
 * as `sensor_msgs::msg::CameraInfo`).
 */
struct FramePacket
{
  std_msgs::msg::Header header;
  cv::Mat color;
  cv::Mat depth;
  std::map<std::string, cv::Mat> images;
  std::map<std::string, ov::Tensor> tensors;
  std::map<std::string, std::any> metadata;

  bool empty() const
  {
    return color.empty() && depth.empty() && images.empty() && tensors.empty();
  }
};
}  // namespace openvino_wrapper_lib

#endif  // OPENVINO_WRAPPER_LIB__FRAME_PACKET_HPP_
