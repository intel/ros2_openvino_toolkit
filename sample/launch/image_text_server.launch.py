# Copyright (c) 2026 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
ROS 2 Launch File: Text Recognition (OCR) Service Server

Reads the text of an image on request with the PaddleOCR PP-OCRv6 models.
The request can limit the reading to regions of the image, e.g. detector boxes:

  ros2 service call /openvino_toolkit/service object_msgs/srv/RecognizeText \\
    "{image_path: /path/to/image.png,
      regions: [{x_offset: 470, y_offset: 280, width: 330, height: 170}]}"
"""

import os
import sys

from launch import LaunchDescription

# Add the launch directory to Python path to import helper
launch_dir = os.path.dirname(os.path.abspath(__file__))
if launch_dir not in sys.path:
    sys.path.insert(0, launch_dir)

import launch_helpers


def generate_launch_description():
    """Generate launch description for the text recognition service."""
    return LaunchDescription(launch_helpers.node_actions(
        'image_text_server', 'image_text_server',
        launch_helpers.resolve_yaml_paths('image_text_server.yaml')))
