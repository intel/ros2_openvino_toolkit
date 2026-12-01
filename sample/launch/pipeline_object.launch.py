# Copyright 2018 Open Source Robotics Foundation, Inc.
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
ROS 2 Launch File: Object Detection Pipeline with Optional Visualization

Launches the OpenVINO object detection pipeline with optional visualization support.

Visualization options:
- viewer:=rviz2  -> Launches RViz2 with custom config
- viewer:=rqt    -> Launches rqt_image_view in standalone mode
- viewer:=none   -> No visualization (default)

Topics published:
- /ros2_openvino_toolkit/detected_objects: Detected objects
- /ros2_openvino_toolkit/image_rviz: Annotated image stream
"""

import os
import sys

# Add the launch directory to Python path to import helper
launch_dir = os.path.dirname(os.path.abspath(__file__))
if launch_dir not in sys.path:
    sys.path.insert(0, launch_dir)

import launch_helpers


def generate_launch_description():
    """Generate launch description for object detection pipeline."""
    return launch_helpers.pipeline_launch_description(
        'pipeline_object.yaml', 'object', ['detected_objects'])
