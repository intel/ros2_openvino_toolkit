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
 * @brief A header file with declaration for HeadPoseDetectionModel Class
 * @file head_pose_detection_model.h
 */

#ifndef OPENVINO_WRAPPER_LIB__OUTPUTS__BASE_OUTPUT_HPP_
#define OPENVINO_WRAPPER_LIB__OUTPUTS__BASE_OUTPUT_HPP_

#include <object_msgs/msg/object_in_box.hpp>
#include <object_msgs/msg/objects_in_boxes.hpp>
#include <object_msgs/msg/emotion.hpp>
#include <object_msgs/msg/emotions_stamped.hpp>
#include <object_msgs/msg/age_gender.hpp>
#include <object_msgs/msg/age_gender_stamped.hpp>
#include <object_msgs/msg/head_pose.hpp>
#include <object_msgs/msg/head_pose_stamped.hpp>
#include <object_msgs/srv/age_gender_srv.hpp>
#include <object_msgs/srv/emotion_srv.hpp>
#include <object_msgs/srv/people.hpp>
#include <object_msgs/srv/head_pose_srv.hpp>
#include <object_msgs/srv/detect_object.hpp>
#include <object_msgs/srv/recognize_text.hpp>
#include <any>
#include <functional>
#include <map>
#include <string>
#include <vector>
#include <memory>

#include "openvino_wrapper_lib/frame_packet.hpp"

#include "openvino_wrapper_lib/inferences/age_gender_detection.hpp"
#include "openvino_wrapper_lib/inferences/base_inference.hpp"
#include "openvino_wrapper_lib/inferences/emotions_detection.hpp"
#include "openvino_wrapper_lib/inferences/face_detection.hpp"
#include "openvino_wrapper_lib/inferences/head_pose_detection.hpp"
#include "openvino_wrapper_lib/inferences/object_detection.hpp"
#include "openvino_wrapper_lib/inferences/object_segmentation.hpp"
#include "openvino_wrapper_lib/inferences/person_reidentification.hpp"
#include "openvino_wrapper_lib/inferences/person_attribs_detection.hpp"
#include "openvino_wrapper_lib/inferences/vehicle_attribs_detection.hpp"
#include "openvino_wrapper_lib/inferences/license_plate_detection.hpp"
#include "openvino_wrapper_lib/inferences/object_segmentation_instance.hpp"
#include "openvino_wrapper_lib/inferences/keypoint_detection.hpp"
#include "openvino_wrapper_lib/inferences/oriented_object_detection.hpp"
#include "openvino_wrapper_lib/inferences/image_classification.hpp"
#include "openvino_wrapper_lib/inferences/depth_estimation.hpp"
#include "openvino_wrapper_lib/inferences/text_recognition.hpp"
#include "opencv2/opencv.hpp"

class Pipeline;
namespace Outputs
{
/**
 * @class BaseOutput
 * @brief This class is a base class for various output devices. It employs
 * visitor pattern to perform different operations to different inference
 * result with different output device
 */
class BaseOutput
{
public:
  explicit BaseOutput(std::string output_name) : output_name_(output_name)
  {
  }
  /**
   * @brief Generate output content according to the license plate detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::LicensePlateDetectionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the vehicle attributes detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::VehicleAttribsDetectionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the person reidentification result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::PersonAttribsDetectionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the person reidentification result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::PersonReidentificationResult>&)
  {
  }
  /**
   * @brief Generate output content according to the object segmentation result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::ObjectSegmentationResult>&)
  {
  }
  /**
   * @brief Generate output content according to the object segmentation result for instance models.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::ObjectSegmentationInstanceResult>&)
  {
  }
  /**
   * @brief Generate output content according to the keypoint detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::KeypointDetectionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the oriented object detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::OrientedObjectDetectionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the image classification result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::ImageClassificationResult>&)
  {
  }
  /**
   * @brief Generate output content according to the depth estimation result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::DepthEstimationResult>&)
  {
  }
  /**
   * @brief Generate output content according to the text recognition (OCR) result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::TextRecognitionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the object detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::ObjectDetectionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the face detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::FaceDetectionResult>&)
  {
  }
  /**
   * @brief Generate output content according to the emotion detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::EmotionsResult>&)
  {
  }
  /**
   * @brief Generate output content according to the age and gender detection
   * result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::AgeGenderResult>&)
  {
  }
  /**
   * @brief Generate output content according to the headpose detection result.
   */
  virtual void accept(const std::vector<openvino_wrapper_lib::HeadPoseResult>&)
  {
  }
  /**
   * @brief Generic type-erased result dispatch for downstream/custom result types.
   * Dispatches to any handler registered via registerResultHandler().
   */
  virtual void acceptAny(const std::string& result_type, const std::any& results)
  {
    auto it = custom_handlers_.find(result_type);
    if (it != custom_handlers_.end()) {
      it->second(results);
    }
  }
  /**
   * @brief Register a custom typed handler for acceptAny() without modifying BaseOutput.
   */
  template <typename T>
  void registerResultHandler(const std::string& result_type, std::function<void(const T&)> handler)
  {
    custom_handlers_[result_type] = [fn = std::move(handler)](const std::any& payload) {
      fn(std::any_cast<const T&>(payload));
    };
  }
  /**
   * @brief Calculate the camera matrix of a frame for image window output, no
         implementation for ros topic output.
   */
  virtual void feedFrame(const cv::Mat&)
  {
  }
  /**
   * @brief Receive a multi-modal FramePacket. Defaults to forwarding packet.color to feedFrame().
   */
  virtual void feedPacket(const openvino_wrapper_lib::FramePacket& packet)
  {
    if (!packet.color.empty()) {
      feedFrame(packet.color);
    }
  }
  /**
   * @brief Show all the contents generated by the accept functions.
   */
  virtual void handleOutput() = 0;

  void setPipeline(Pipeline* const pipeline);
  virtual void setServiceResponse(std::shared_ptr<object_msgs::srv::DetectObject::Response> response)
  {
  }
  virtual void setServiceResponse(std::shared_ptr<object_msgs::srv::AgeGenderSrv::Response> response)
  {
  }
  virtual void setServiceResponse(std::shared_ptr<object_msgs::srv::EmotionSrv::Response> response)
  {
  }
  virtual void setServiceResponse(std::shared_ptr<object_msgs::srv::HeadPoseSrv::Response> response)
  {
  }
  virtual void setServiceResponse(std::shared_ptr<object_msgs::srv::People::Response> response)
  {
  }
  virtual void setServiceResponse(std::shared_ptr<object_msgs::srv::RecognizeText::Response> response)
  {
  }
  Pipeline* getPipeline() const;
  cv::Mat getFrame() const;
  virtual void clearData()
  {
  }

protected:
  cv::Mat frame_;
  Pipeline* pipeline_;
  std::string output_name_;
  std::map<std::string, std::function<void(const std::any&)>> custom_handlers_;
};
}  // namespace Outputs
#endif  // OPENVINO_WRAPPER_LIB__OUTPUTS__BASE_OUTPUT_HPP_
