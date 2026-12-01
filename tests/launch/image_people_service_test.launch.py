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
ROS 2 test launch file: Image People Service Test.

Launches the OpenVINO people analytics service for automated testing.
"""

import os
import sys

launch_dir = os.path.dirname(os.path.abspath(__file__))
if launch_dir not in sys.path:
    sys.path.insert(0, launch_dir)

import test_launch_helpers


def generate_launch_description():
    """Generate launch description for image people service test."""
    return test_launch_helpers.server_launch_description(
        'image_people_service_test.yaml', 'image_people_server', 'image_people_test_server')
