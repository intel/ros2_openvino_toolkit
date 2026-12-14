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

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <openvino/openvino.hpp>
#include <openvino/op/parameter.hpp>
#include <openvino/op/relu.hpp>
#include <openvino/op/result.hpp>
#include <openvino_param_lib/param_manager.hpp>

#include <any>
#include <memory>
#include <string>
#include <vector>

#include "openvino_wrapper_lib/frame_packet.hpp"
#include "openvino_wrapper_lib/inferences/model_inference_impl.hpp"
#include "openvino_wrapper_lib/inputs/base_input.hpp"
#include "openvino_wrapper_lib/models/base_model.hpp"
#include "openvino_wrapper_lib/outputs/base_output.hpp"
#include "openvino_wrapper_lib/outputs/ros_topic_output.hpp"
#include "openvino_wrapper_lib/pipeline_manager.hpp"

namespace
{
// Custom downstream result type (not known to BaseOutput)
class CustomGraspResult : public openvino_wrapper_lib::Result
{
public:
  CustomGraspResult(const cv::Rect& loc, float score) : Result(loc), score_(score)
  {
  }
  float score() const
  {
    return score_;
  }

private:
  float score_;
};

// Custom multi-modal RGB-D input populating FramePacket
class MockRGBDInput : public Input::BaseInputDevice
{
public:
  bool initialize() override
  {
    setInitStatus(true);
    return true;
  }
  bool initialize(size_t, size_t) override
  {
    return initialize();
  }
  bool read(cv::Mat* frame) override
  {
    *frame = cv::Mat(16, 24, CV_8UC3, cv::Scalar(10, 20, 30));
    return true;
  }
  bool readPacket(openvino_wrapper_lib::FramePacket& packet) override
  {
    packet = openvino_wrapper_lib::FramePacket();
    packet.header.frame_id = "camera_depth_optical_frame";
    packet.color = cv::Mat(16, 24, CV_8UC3, cv::Scalar(10, 20, 30));
    packet.depth = cv::Mat(16, 24, CV_16UC1, cv::Scalar(1500));
    packet.metadata["fx"] = 615.0f;
    return true;
  }
};

// Custom downstream model using an in-memory OpenVINO graph
class MockGraspModel : public Models::BaseModel
{
public:
  MockGraspModel() : BaseModel("", "in_memory_grasp.xml", 1)
  {
    auto param = std::make_shared<ov::op::v0::Parameter>(ov::element::f32, ov::Shape{ 1, 2 });
    auto relu = std::make_shared<ov::op::v0::Relu>(param);
    auto res = std::make_shared<ov::op::v0::Result>(relu);
    model_ = std::make_shared<ov::Model>(ov::ResultVector{ res }, ov::ParameterVector{ param }, "mock_grasp");
  }

  const std::string getModelCategory() const override
  {
    return "CustomGrasp";
  }

  bool enqueue(const std::shared_ptr<Engines::Engine>& engine, const cv::Mat&, const cv::Rect&) override
  {
    float* data = engine->getRequest().get_input_tensor().data<float>();
    data[0] = -1.0f;
    data[1] = 0.88f;
    return true;
  }

  bool fetchResults(const std::shared_ptr<Engines::Engine>& engine, std::vector<CustomGraspResult>& results,
                    double thresh)
  {
    const float* out = engine->getRequest().get_output_tensor().data<float>();
    if (out[1] >= thresh) {
      results.emplace_back(cv::Rect(2, 4, 8, 8), out[1]);
    }
    return true;
  }

protected:
  bool updateLayerProperty(std::shared_ptr<ov::Model>&) override
  {
    return true;
  }
};

// Custom downstream inference overriding enqueuePacket to inspect depth & metadata
class MockGraspInference : public openvino_wrapper_lib::ModelInference<MockGraspModel, CustomGraspResult>
{
public:
  explicit MockGraspInference(double thresh) : ModelInference(thresh)
  {
  }

  bool enqueuePacket(const openvino_wrapper_lib::FramePacket& packet, const cv::Rect& roi) override
  {
    saw_depth = !packet.depth.empty() && packet.depth.at<uint16_t>(0, 0) == 1500;
    auto it = packet.metadata.find("fx");
    if (it != packet.metadata.end()) {
      saw_fx = std::any_cast<float>(it->second);
    }
    return ModelInference::enqueue(packet.color, roi);
  }

  bool saw_depth = false;
  float saw_fx = 0.0f;
};

class MockGraspOutput : public Outputs::BaseOutput
{
public:
  explicit MockGraspOutput(const std::string& name) : BaseOutput(name)
  {
    registerResultHandler<std::vector<CustomGraspResult>>("CustomGrasp",
                                                          [this](const auto& results) { received_results = results; });
  }

  void feedPacket(const openvino_wrapper_lib::FramePacket& packet) override
  {
    saw_packet_frame_id = packet.header.frame_id;
    saw_packet_depth = !packet.depth.empty();
  }

  void handleOutput() override
  {
    ++handle_count;
  }

  std::vector<CustomGraspResult> received_results;
  std::string saw_packet_frame_id;
  bool saw_packet_depth = false;
  int handle_count = 0;
};
}  // namespace

TEST(Phase2ExtensibilityTest, CustomFactoriesFramePacketAndAcceptAnyEndToEnd)
{
  // Non-singleton local managers (does not touch PipelineManager::getInstance or ParamManager::getInstance)
  PipelineManager manager;
  Params::ParamManager local_params;
  auto common = local_params.getCommon();

  EXPECT_TRUE(manager.hasInputFactory("ImageTopic"));
  EXPECT_TRUE(manager.hasOutputFactory("RosTopic"));
  EXPECT_TRUE(manager.hasInferenceFactory("ObjectDetection"));
  EXPECT_FALSE(manager.hasInferenceFactory("CustomGrasp"));

  std::shared_ptr<MockGraspInference> captured_infer;
  std::shared_ptr<MockGraspOutput> captured_output;

  manager.registerInputFactory("MockRGBD",
                               [](const PipelineManager::PipelineData&) { return std::make_shared<MockRGBDInput>(); });
  manager.registerOutputFactory("MockGraspOut", [&captured_output](const PipelineManager::PipelineData& pdata) {
    captured_output = std::make_shared<MockGraspOutput>(pdata.params.name);
    return captured_output;
  });
  manager.registerInferenceFactory(
      "CustomGrasp",
      [&captured_infer](const Params::ParamManager::InferenceRawData& infer, Engines::EngineManager& engine_mgr,
                        const Params::ParamManager::CommonRawData& common_cfg) {
        auto model = std::make_shared<MockGraspModel>();
        const ov::AnyMap props = Engines::EngineManager::buildCompileProperties(common_cfg, infer);
        auto engine = engine_mgr.createEngine(infer.engine, model, props);
        captured_infer = std::make_shared<MockGraspInference>(infer.confidence_threshold);
        captured_infer->loadNetwork(model);
        captured_infer->loadEngine(engine);
        return captured_infer;
      });

  Params::ParamManager::PipelineRawData pipe_cfg;
  pipe_cfg.name = "grasp_test";
  pipe_cfg.inputs = { "MockRGBD" };
  pipe_cfg.outputs = { "MockGraspOut" };
  Params::ParamManager::InferenceRawData infer_cfg;
  infer_cfg.name = "CustomGrasp";
  infer_cfg.engine = "CPU";
  infer_cfg.confidence_threshold = 0.5f;
  pipe_cfg.infers = { infer_cfg };
  pipe_cfg.connects.insert({ "MockRGBD", "CustomGrasp" });
  pipe_cfg.connects.insert({ "CustomGrasp", "MockGraspOut" });

  auto pipeline = manager.createPipeline(pipe_cfg, nullptr, &common);
  ASSERT_NE(pipeline, nullptr);
  ASSERT_NE(captured_infer, nullptr);
  ASSERT_NE(captured_output, nullptr);

  pipeline->runOnce();

  EXPECT_TRUE(captured_infer->saw_depth);
  EXPECT_FLOAT_EQ(captured_infer->saw_fx, 615.0f);
  EXPECT_EQ(captured_output->saw_packet_frame_id, "camera_depth_optical_frame");
  EXPECT_TRUE(captured_output->saw_packet_depth);
  EXPECT_EQ(captured_output->handle_count, 1);
  ASSERT_EQ(captured_output->received_results.size(), 1u);
  EXPECT_FLOAT_EQ(captured_output->received_results[0].score(), 0.88f);
  EXPECT_EQ(captured_output->received_results[0].getLocation(), cv::Rect(2, 4, 8, 8));
}

TEST(Phase2ExtensibilityTest, RosTopicOutputCreatesPublishersLazily)
{
  auto node = rclcpp::Node::make_shared("lazy_ros_topic_output_test");
  auto output = std::make_shared<Outputs::RosTopicOutput>("lazy_pipe", node);

  // Before any accept()+handleOutput(), no /openvino_toolkit/lazy_pipe/* topics should exist.
  // Exclude ROS 2 Lyrical rosidl_buffer companion topics (e.g. .../_buf_cpu).
  auto count_pipe_topics = [&node]() {
    int count = 0;
    for (const auto& entry : node->get_topic_names_and_types()) {
      if (entry.first.rfind("/openvino_toolkit/lazy_pipe/", 0) == 0 &&
          entry.first.find("/_buf_") == std::string::npos) {
        ++count;
      }
    }
    return count;
  };
  EXPECT_EQ(count_pipe_topics(), 0);

  // Wire a minimal pipeline so handleOutput() can fetch the header and publish one topic.
  Pipeline pipeline("lazy_pipe");
  pipeline.add("MockRGBD", std::make_shared<MockRGBDInput>());
  pipeline.add("RosTopic", output);

  openvino_wrapper_lib::ObjectDetectionResult det(cv::Rect(1, 2, 10, 20));
  det.setLabel("cup");
  det.setConfidence(0.95f);
  output->accept(std::vector<openvino_wrapper_lib::ObjectDetectionResult>{ det });
  output->handleOutput();

  EXPECT_EQ(count_pipe_topics(), 1);
}

int main(int argc, char* argv[])
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
