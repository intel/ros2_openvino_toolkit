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
#include <ament_index_cpp/get_package_prefix.hpp>
#include <class_loader/class_loader.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <vision_msgs/msg/classification.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <openvino/openvino.hpp>
#include <openvino/op/parameter.hpp>
#include <openvino/op/relu.hpp>
#include <openvino/op/result.hpp>
#include <openvino_msgs/srv/pipeline_srv.hpp>
#include <openvino_param_lib/param_manager.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "openvino_wrapper_lib/engines/engine_manager.hpp"
#include "openvino_wrapper_lib/inferences/image_classification.hpp"
#include "openvino_wrapper_lib/inferences/object_detection.hpp"
#include "openvino_wrapper_lib/inferences/oriented_object_detection.hpp"
#include "openvino_wrapper_lib/inputs/base_input.hpp"
#include "openvino_wrapper_lib/models/base_model.hpp"
#include "openvino_wrapper_lib/outputs/vision_msgs_output.hpp"
#include "openvino_wrapper_lib/pipeline.hpp"
#include "openvino_wrapper_lib/pipeline_manager.hpp"
#include "openvino_wrapper_lib/services/pipeline_processing_server.hpp"
#include "openvino_wrapper_lib/slog.hpp"
#include "openvino_wrapper_lib/utils/path_resolver.hpp"

namespace
{
class InMemoryReluModel : public Models::BaseModel
{
public:
  InMemoryReluModel() : BaseModel("", "relu_pool.xml", 1)
  {
    auto param = std::make_shared<ov::op::v0::Parameter>(ov::element::f32, ov::Shape{ 1, 4 });
    auto relu = std::make_shared<ov::op::v0::Relu>(param);
    auto res = std::make_shared<ov::op::v0::Result>(relu);
    model_ = std::make_shared<ov::Model>(ov::ResultVector{ res }, ov::ParameterVector{ param }, "relu_pool");
  }

  const std::string getModelCategory() const override
  {
    return "InMemoryReluModel";
  }

protected:
  bool updateLayerProperty(std::shared_ptr<ov::Model>&) override
  {
    return true;
  }
};

class DummyHeaderInput : public Input::BaseInputDevice
{
public:
  bool initialize() override
  {
    std_msgs::msg::Header h;
    h.frame_id = "camera_color_optical_frame";
    setHeader(h);
    lockHeader();
    return true;
  }
  bool initialize(size_t, size_t) override
  {
    return initialize();
  }
  bool read(cv::Mat*) override
  {
    return false;
  }
};
}  // namespace

TEST(Phase3Ros2Test, PathResolverExpandsEnvPackageAndPlaceholders)
{
  setenv("OV_TEST_ROOT", "/tmp/ov_test_root", 1);
  setenv("OPENVINO_TOOLKIT_DIR", "/tmp/ov_toolkit_custom", 1);

  EXPECT_EQ(openvino_wrapper_lib::resolvePath("${OV_TEST_ROOT}/models/m.xml"), "/tmp/ov_test_root/models/m.xml");
  EXPECT_EQ(openvino_wrapper_lib::resolvePath("<OPENVINO_NODE_SHARE>/models/m.xml"),
            "/tmp/ov_toolkit_custom/models/m.xml");

  const std::string pkg_path = openvino_wrapper_lib::resolvePath("package://openvino_wrapper_lib/package.xml");
  EXPECT_NE(pkg_path.find("openvino_wrapper_lib"), std::string::npos);
  EXPECT_EQ(pkg_path.find("package://"), std::string::npos);

  unsetenv("OV_TEST_ROOT");
  unsetenv("OPENVINO_TOOLKIT_DIR");
}

TEST(Phase3Ros2Test, SlogRoutesThroughRcutils)
{
  EXPECT_NO_THROW({
    slog::debug << "phase3 debug message " << 1 << slog::endl;
    slog::info << "phase3 info message " << 2 << slog::endl;
    slog::warn << "phase3 warn message " << 3 << slog::endl;
    slog::err << "phase3 err message " << 4 << slog::endl;
  });
}

TEST(Phase3Ros2Test, EngineAsyncRequestPoolSizesAndAcquiresConcurrently)
{
  auto model = std::make_shared<InMemoryReluModel>();
  Engines::EngineManager manager;

  // Latency mode defaults to pool size 1
  auto latency_engine =
      manager.createEngine("CPU", model, { ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY) });
  ASSERT_NE(latency_engine, nullptr);
  EXPECT_EQ(latency_engine->getPoolSize(), 1u);

  // Explicit num_requests sizes the pool accordingly
  auto pool_engine = manager.createEngine("CPU", model, { ov::hint::num_requests(3) });
  ASSERT_NE(pool_engine, nullptr);
  EXPECT_EQ(pool_engine->getPoolSize(), 3u);
  EXPECT_GE(pool_engine->getOptimalNumberOfRequests(), 1u);

  // Run 6 concurrent requests across 3 pool slots
  std::atomic<int> succeeded{ 0 };
  std::vector<std::thread> workers;
  for (int i = 0; i < 6; ++i) {
    workers.emplace_back([&, i]() {
      const size_t idx = pool_engine->acquireRequestIndex();
      auto& req = pool_engine->getRequest(idx);
      float* in = req.get_input_tensor().data<float>();
      in[0] = -1.0f;
      in[1] = static_cast<float>(i + 1);
      in[2] = 0.0f;
      in[3] = 2.0f;
      req.infer();
      const float* out = req.get_output_tensor().data<float>();
      if (out[0] == 0.0f && out[1] == static_cast<float>(i + 1) && out[3] == 2.0f) {
        succeeded.fetch_add(1);
      }
      pool_engine->releaseRequestIndex(idx);
    });
  }
  for (auto& t : workers) {
    t.join();
  }
  EXPECT_EQ(succeeded.load(), 6);
}

TEST(Phase3Ros2Test, VisionMsgsOutputPublishesDetectionsObbAndClassification)
{
  auto node = rclcpp::Node::make_shared("phase3_vision_msgs_test");
  auto output = std::make_shared<Outputs::VisionMsgsOutput>("vm_pipe", node);

  Pipeline pipeline("vm_pipe");
  auto input = std::make_shared<DummyHeaderInput>();
  input->initialize();
  pipeline.add("Dummy", input);
  pipeline.add("VisionMsgsTopic", output);

  vision_msgs::msg::Detection2DArray::SharedPtr rx_det;
  vision_msgs::msg::Detection2DArray::SharedPtr rx_obb;
  vision_msgs::msg::Classification::SharedPtr rx_cls;

  auto sub_det = node->create_subscription<vision_msgs::msg::Detection2DArray>(
      "/openvino_toolkit/vm_pipe/vision_detections", 10,
      [&rx_det](const vision_msgs::msg::Detection2DArray::SharedPtr msg) { rx_det = msg; });
  auto sub_obb = node->create_subscription<vision_msgs::msg::Detection2DArray>(
      "/openvino_toolkit/vm_pipe/vision_oriented_detections", 10,
      [&rx_obb](const vision_msgs::msg::Detection2DArray::SharedPtr msg) { rx_obb = msg; });
  auto sub_cls = node->create_subscription<vision_msgs::msg::Classification>(
      "/openvino_toolkit/vm_pipe/vision_classification", 10,
      [&rx_cls](const vision_msgs::msg::Classification::SharedPtr msg) { rx_cls = msg; });

  openvino_wrapper_lib::ObjectDetectionResult det(cv::Rect(10, 20, 40, 60));
  det.setLabel("bottle");
  det.setConfidence(0.92f);

  openvino_wrapper_lib::OrientedObjectDetectionResult obb(
      cv::RotatedRect(cv::Point2f(50, 60), cv::Size2f(20, 10), 90.0f));
  obb.setLabel("box");
  obb.setConfidence(0.85f);

  openvino_wrapper_lib::ImageClassificationResult cls(cv::Rect(0, 0, 100, 100));
  cls.setLabel("mug");
  cls.setConfidence(0.99f);

  // Publish twice so the lazy publishers are discovered and delivered cleanly.
  for (int i = 0; i < 5 && (rx_det == nullptr || rx_obb == nullptr || rx_cls == nullptr); ++i) {
    output->accept(std::vector<openvino_wrapper_lib::ObjectDetectionResult>{ det });
    output->accept(std::vector<openvino_wrapper_lib::OrientedObjectDetectionResult>{ obb });
    output->accept(std::vector<openvino_wrapper_lib::ImageClassificationResult>{ cls });
    output->handleOutput();
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  ASSERT_NE(rx_det, nullptr);
  ASSERT_EQ(rx_det->detections.size(), 1u);
  EXPECT_EQ(rx_det->header.frame_id, "camera_color_optical_frame");
  EXPECT_DOUBLE_EQ(rx_det->detections[0].bbox.center.position.x, 30.0);
  EXPECT_DOUBLE_EQ(rx_det->detections[0].bbox.center.position.y, 50.0);
  EXPECT_DOUBLE_EQ(rx_det->detections[0].bbox.size_x, 40.0);
  EXPECT_DOUBLE_EQ(rx_det->detections[0].bbox.size_y, 60.0);
  ASSERT_EQ(rx_det->detections[0].results.size(), 1u);
  EXPECT_EQ(rx_det->detections[0].results[0].hypothesis.class_id, "bottle");
  EXPECT_NEAR(rx_det->detections[0].results[0].hypothesis.score, 0.92, 1e-5);

  ASSERT_NE(rx_obb, nullptr);
  ASSERT_EQ(rx_obb->detections.size(), 1u);
  EXPECT_NEAR(rx_obb->detections[0].bbox.center.theta, M_PI / 2.0, 1e-5);

  ASSERT_NE(rx_cls, nullptr);
  ASSERT_EQ(rx_cls->results.size(), 1u);
  EXPECT_EQ(rx_cls->results[0].class_id, "mug");
  EXPECT_NEAR(rx_cls->results[0].score, 0.99, 1e-5);
}

TEST(Phase3Ros2Test, ComposablePipelineLifecycleTransitions)
{
  const std::string lib_path = ament_index_cpp::get_package_prefix("openvino_node") + "/lib/libcomposable_pipeline.so";
  class_loader::ClassLoader loader(lib_path);
  const auto classes = loader.getAvailableClasses<rclcpp_components::NodeFactory>();
  ASSERT_FALSE(classes.empty());

  auto factory = loader.createInstance<rclcpp_components::NodeFactory>(classes.front());
  ASSERT_NE(factory, nullptr);

  // 1. Empty config_path must fail configure cleanly and stay UNCONFIGURED
  {
    auto wrapper = factory->create_node_instance(rclcpp::NodeOptions());
    auto lifecycle_node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(wrapper.get_node_instance());
    ASSERT_NE(lifecycle_node, nullptr);
    EXPECT_EQ(lifecycle_node->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(lifecycle_node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }

  // 2. Valid minimal YAML drives full configure -> activate -> deactivate -> cleanup cycle
  const std::string yaml_path = "/tmp/test_composable_lifecycle.yaml";
  {
    std::ofstream out(yaml_path);
    out << "Pipelines:\n"
        << "- name: lc_pipe\n"
        << "  inputs: [ImageTopic]\n"
        << "  infers: []\n"
        << "  outputs: [RosTopic, RViz]\n"
        << "  connects: []\n"
        << "OpenvinoCommon:\n"
        << "  camera_topic: /lc_test/image_raw\n";
  }

  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("config_path", yaml_path),
      rclcpp::Parameter("device", "CPU"),
      rclcpp::Parameter("headless", true),
  });
  {
    auto wrapper = factory->create_node_instance(opts);
    auto lifecycle_node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(wrapper.get_node_instance());
    ASSERT_NE(lifecycle_node, nullptr);

    EXPECT_EQ(lifecycle_node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(lifecycle_node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(lifecycle_node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(lifecycle_node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }
  std::remove(yaml_path.c_str());
}

TEST(Phase3Ros2Test, PipelineProcessingServerCommands)
{
  auto io_node = rclcpp::Node::make_shared("phase3_srv_io");
  Params::ParamManager::PipelineRawData pipe_cfg;
  pipe_cfg.name = "srv_test_pipe";
  pipe_cfg.inputs = { "ImageTopic" };
  pipe_cfg.outputs = { "RosTopic" };
  ASSERT_NE(PipelineManager::getInstance().createPipeline(pipe_cfg, io_node), nullptr);

  auto server_node =
      std::make_shared<vino_service::PipelineProcessingServer<openvino_msgs::srv::PipelineSrv>>("phase3_pipe_srv");
  auto client_node = rclcpp::Node::make_shared("phase3_pipe_client");
  auto client = client_node->create_client<openvino_msgs::srv::PipelineSrv>("/openvino_toolkit/pipeline_service");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(server_node);
  exec.add_node(client_node);

  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  auto call_cmd = [&](const std::string& cmd, const std::string& val) {
    auto req = std::make_shared<openvino_msgs::srv::PipelineSrv::Request>();
    req->pipeline_request.cmd = cmd;
    req->pipeline_request.value = val;
    auto future = client->async_send_request(req);
    EXPECT_EQ(exec.spin_until_future_complete(future, std::chrono::seconds(5)), rclcpp::FutureReturnCode::SUCCESS);
    return future.get();
  };

  auto find_status = [](const openvino_msgs::srv::PipelineSrv::Response::SharedPtr& resp, const std::string& name) {
    for (const auto& p : resp->pipelines) {
      if (p.name == name) {
        return p.running_status;
      }
    }
    return std::string();
  };

  auto resp = call_cmd("PAUSE_PIPELINE", "srv_test_pipe");
  EXPECT_EQ(find_status(resp, "srv_test_pipe"), std::to_string(PipelineManager::PipelineState_ThreadPasued));

  resp = call_cmd("RUN_PIPELINE", "srv_test_pipe");
  EXPECT_EQ(find_status(resp, "srv_test_pipe"), std::to_string(PipelineManager::PipelineState_ThreadRunning));

  resp = call_cmd("STOP_PIPELINE", "srv_test_pipe");
  EXPECT_EQ(find_status(resp, "srv_test_pipe"), std::to_string(PipelineManager::PipelineState_ThreadStopped));

  resp = call_cmd("GET_PIPELINE", "");
  EXPECT_EQ(find_status(resp, "srv_test_pipe"), std::to_string(PipelineManager::PipelineState_ThreadStopped));
}

int main(int argc, char* argv[])
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
