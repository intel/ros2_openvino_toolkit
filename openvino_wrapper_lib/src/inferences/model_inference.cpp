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
 * @brief Implementation of the ModelInference class and its instantiations
 * @file model_inference.cpp
 */
#include "openvino_wrapper_lib/inferences/model_inference_impl.hpp"
#include "openvino_wrapper_lib/models/depth_estimation_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/image_classification_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/keypoint_detection_yolo26_model.hpp"
#include "openvino_wrapper_lib/models/oriented_object_detection_yolo26_model.hpp"

namespace openvino_wrapper_lib
{
template class ModelInference<Models::KeypointDetectionYolo26Model, KeypointDetectionResult>;
template class ModelInference<Models::OrientedObjectDetectionYolo26Model, OrientedObjectDetectionResult>;
template class ModelInference<Models::ImageClassificationYolo26Model, ImageClassificationResult>;
template class ModelInference<Models::DepthEstimationYolo26Model, DepthEstimationResult>;
}  // namespace openvino_wrapper_lib
