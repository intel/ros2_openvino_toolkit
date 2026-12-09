# Copyright (c) 2026 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# This message can represent one line of text recognized in an image (OCR)
string text                               # recognized text, UTF-8
float32 confidence                        # recognition confidence, 0 to 1
sensor_msgs/RegionOfInterest roi          # upright box around the text line in the image
geometry_msgs/Point32[4] polygon          # corners of the (possibly rotated) text line in the image, in pixels: top-left, top-right, bottom-right, bottom-left of the text; z is 0
sensor_msgs/RegionOfInterest source_roi   # region the text was searched in: the box of the upstream detection, the requested region or the whole image
