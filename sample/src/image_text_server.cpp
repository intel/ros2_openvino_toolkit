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

#include <object_msgs/srv/recognize_text.hpp>
#include <rclcpp/rclcpp.hpp>
#include <iostream>
#include <memory>
#include <string>

#include "openvino_wrapper_lib/services/frame_processing_server.hpp"
#include "utility.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  std::string config_path = getConfigPath(argc, argv);

  try {
    auto node = std::make_shared<vino_service::FrameProcessingServer<object_msgs::srv::RecognizeText>>(
        "frame_processing_server", config_path);
    rclcpp::spin(node);
  } catch (std::exception& e) {
    std::cout << e.what() << std::endl;
  } catch (...) {
    std::cout << "[ERROR] [frame_processing_server]: "
              << "exception caught" << std::endl;
  }

  return 0;
}
