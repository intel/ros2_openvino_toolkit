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
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <openvino/openvino.hpp>
#include <openvino/op/constant.hpp>
#include <openvino/op/parameter.hpp>
#include <openvino/op/relu.hpp>
#include <openvino/op/result.hpp>
#include <openvino/op/topk.hpp>
#include <openvino_param_lib/param_manager.hpp>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "openvino_wrapper_lib/engines/engine_manager.hpp"
#include "openvino_wrapper_lib/inferences/object_detection.hpp"
#include "openvino_wrapper_lib/inputs/image_topic.hpp"
#include "openvino_wrapper_lib/models/attributes/base_attribute.hpp"
#include "openvino_wrapper_lib/models/base_model.hpp"
#include "openvino_wrapper_lib/models/object_detection_yolo26_model.hpp"
#include "openvino_wrapper_lib/pipeline_manager.hpp"

namespace
{
class AspectRatioTestModel : public Models::BaseModel
{
public:
  AspectRatioTestModel(int target_w, int target_h) : BaseModel("", "dummy.xml", 1)
  {
    setInputWidth(target_w);
    setInputHeight(target_h);
  }

  const std::string getModelCategory() const override
  {
    return "AspectRatioTestModel";
  }

  cv::Mat callExtend(const cv::Mat& input)
  {
    return extendFrameToInputRatio(input);
  }

  void setOvModel(std::shared_ptr<ov::Model> ov_model)
  {
    model_ = std::move(ov_model);
  }

protected:
  bool updateLayerProperty(std::shared_ptr<ov::Model>&) override
  {
    return true;
  }
};

class SyntheticYolo26Model : public Models::ObjectDetectionYolo26Model
{
public:
  SyntheticYolo26Model(const std::string& label_path, std::shared_ptr<ov::Model> ov_model, cv::Size frame_size,
                       float rx, float ry)
    : ObjectDetectionYolo26Model(label_path, "synthetic_yolo26.xml", 1)
  {
    model_ = std::move(ov_model);
    loadLabelsFromFile(label_path);
    setFrameSize(frame_size.width, frame_size.height);
    setFrameResizeeRatioWidth(rx);
    setFrameResizeeRatioHeight(ry);
  }
};
}  // namespace

TEST(Phase1RuntimeTest, EngineManagerDeviceProbing)
{
  Engines::EngineManager manager;
  const auto devices = manager.getAvailableDevices();
  EXPECT_FALSE(devices.empty());
  EXPECT_TRUE(manager.isDeviceAvailable("CPU"));
  EXPECT_TRUE(manager.isDeviceAvailable("AUTO"));
  EXPECT_TRUE(manager.isDeviceAvailable("AUTO:GPU,CPU"));
  EXPECT_TRUE(manager.isDeviceAvailable("HETERO:GPU,CPU"));
  EXPECT_FALSE(manager.isDeviceAvailable("NONEXISTENT_DEVICE_XYZ"));
  EXPECT_FALSE(manager.isDeviceAvailable(""));
  EXPECT_NO_THROW(manager.logAvailableDevices());
}

TEST(Phase1RuntimeTest, EngineManagerBuildCompileProperties)
{
  Params::ParamManager::CommonRawData common;
  common.enable_performance_count = true;
  common.cache_dir = "/tmp/ov_common_cache";
  common.ov_properties["performance_mode"] = "LATENCY";
  common.ov_properties["inference_num_threads"] = "4";

  Params::ParamManager::InferenceRawData infer;
  infer.cache_dir = "/tmp/ov_infer_cache";
  infer.ov_properties["performance_mode"] = "THROUGHPUT";
  infer.ov_properties["num_streams"] = "2";
  infer.ov_properties["CUSTOM_PROP"] = "custom_value";

  const ov::AnyMap props = Engines::EngineManager::buildCompileProperties(common, infer);
  EXPECT_EQ(props.at(ov::enable_profiling.name()).as<bool>(), true);
  EXPECT_EQ(props.at(ov::cache_dir.name()).as<std::string>(), "/tmp/ov_infer_cache");
  EXPECT_EQ(props.at(ov::hint::performance_mode.name()).as<ov::hint::PerformanceMode>(),
            ov::hint::PerformanceMode::THROUGHPUT);
  EXPECT_EQ(props.at(ov::inference_num_threads.name()).as<int32_t>(), 4);
  EXPECT_EQ(props.at(ov::num_streams.name()).as<ov::streams::Num>(), ov::streams::Num(2));
  EXPECT_EQ(props.at("CUSTOM_PROP").as<std::string>(), "custom_value");
}

TEST(Phase1RuntimeTest, ParamManagerParsesOpenvinoCommonAndProperties)
{
  const std::string yaml_path = "/tmp/test_phase1_ov_props.yaml";
  {
    std::ofstream out(yaml_path);
    out << "Pipelines:\n"
        << "- name: test_pipe\n"
        << "  inputs: [StandardCamera]\n"
        << "  infers:\n"
        << "    - name: ObjectDetection\n"
        << "      model: /tmp/dummy.xml\n"
        << "      engine: CPU\n"
        << "      cache_dir: /tmp/infer_cache\n"
        << "      ov_properties:\n"
        << "        performance_mode: LATENCY\n"
        << "        num_streams: 1\n"
        << "  outputs: [RosTopic]\n"
        << "OpenvinoCommon:\n"
        << "  camera_topic: /custom/image_raw\n"
        << "  enable_performance_count: true\n"
        << "  cache_dir: /tmp/common_cache\n"
        << "  ov_properties:\n"
        << "    inference_num_threads: 2\n";
  }

  Params::ParamManager::getInstance().parse(yaml_path);
  std::remove(yaml_path.c_str());

  const auto common = Params::ParamManager::getInstance().getCommon();
  EXPECT_EQ(common.camera_topic, "/custom/image_raw");
  EXPECT_TRUE(common.enable_performance_count);
  EXPECT_EQ(common.cache_dir, "/tmp/common_cache");
  EXPECT_EQ(common.ov_properties.at("inference_num_threads"), "2");

  const auto pipelines = Params::ParamManager::getInstance().getPipelines();
  ASSERT_EQ(pipelines.size(), 1u);
  ASSERT_EQ(pipelines[0].infers.size(), 1u);
  EXPECT_EQ(pipelines[0].infers[0].cache_dir, "/tmp/infer_cache");
  EXPECT_EQ(pipelines[0].infers[0].ov_properties.at("performance_mode"), "LATENCY");
  EXPECT_EQ(pipelines[0].infers[0].ov_properties.at("num_streams"), "1");
}

TEST(Phase1RuntimeTest, ExtendFrameToInputRatioNonSquare)
{
  // Target aspect ratio 2:1 (e.g., 640x320)
  AspectRatioTestModel wide_model(640, 320);

  // Input wider than target (4:1 -> 400x100): must pad height to 200 (400 / 2.0), NOT 800 (400 * 2.0)
  cv::Mat ultra_wide(100, 400, CV_8UC3, cv::Scalar(10, 20, 30));
  cv::Mat padded_wide = wide_model.callExtend(ultra_wide);
  EXPECT_EQ(padded_wide.cols, 400);
  EXPECT_EQ(padded_wide.rows, 200);

  // Input narrower than target (1:1 -> 200x200): must pad width to 400 (200 * 2.0)
  cv::Mat square(200, 200, CV_8UC3, cv::Scalar(10, 20, 30));
  cv::Mat padded_square = wide_model.callExtend(square);
  EXPECT_EQ(padded_square.cols, 400);
  EXPECT_EQ(padded_square.rows, 200);
}

TEST(Phase1RuntimeTest, ModelAttributeIsVerified)
{
  Models::ModelAttribute attr("test_model");
  attr.setMaxProposalCount(100);
  attr.setObjectSize(7);
  attr.setInputHeight(300);
  attr.setInputWidth(300);
  EXPECT_FALSE(attr.isVerified());

  attr.addInputInfo("input0", "images");
  attr.addOutputInfo("output0", "detections");
  EXPECT_TRUE(attr.isVerified());
}

TEST(Phase1RuntimeTest, ImageTopicThreadSafeReadAndStop)
{
  auto node = rclcpp::Node::make_shared("phase1_image_topic_test");
  const std::string topic = "/phase1_test/image_raw";
  Input::ImageTopic input(node, topic);
  ASSERT_TRUE(input.initialize());

  auto pub = node->create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::QoS(1).best_effort());

  cv::Mat received;
  bool got_frame = false;
  std::thread reader([&]() {
    for (int attempt = 0; attempt < 40 && !got_frame; ++attempt) {
      if (input.read(&received)) {
        got_frame = true;
      }
    }
  });

  cv::Mat sample(32, 48, CV_8UC3, cv::Scalar(1, 2, 3));
  auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", sample).toImageMsg();
  for (int i = 0; i < 20 && !got_frame; ++i) {
    pub->publish(*msg);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  input.stop();
  reader.join();

  EXPECT_TRUE(got_frame);
  EXPECT_EQ(received.rows, 32);
  EXPECT_EQ(received.cols, 48);
}

TEST(Phase1RuntimeTest, EngineManagerCompileAndInferInMemoryModel)
{
  auto param = std::make_shared<ov::op::v0::Parameter>(ov::element::f32, ov::Shape{ 1, 4 });
  auto relu = std::make_shared<ov::op::v0::Relu>(param);
  auto result = std::make_shared<ov::op::v0::Result>(relu);
  auto ov_model = std::make_shared<ov::Model>(ov::ResultVector{ result }, ov::ParameterVector{ param }, "relu_test");

  auto model = std::make_shared<AspectRatioTestModel>(4, 1);
  model->setOvModel(ov_model);

  const std::filesystem::path cache_dir = std::filesystem::temp_directory_path() / "ov_phase1_cache_test";
  std::filesystem::remove_all(cache_dir);

  Params::ParamManager::CommonRawData common;
  common.enable_performance_count = true;
  common.cache_dir = cache_dir.string();
  Params::ParamManager::InferenceRawData infer;
  infer.ov_properties["performance_mode"] = "LATENCY";

  const ov::AnyMap props = Engines::EngineManager::buildCompileProperties(common, infer);
  Engines::EngineManager manager;
  auto engine = manager.createEngine("CPU", model, props);
  ASSERT_NE(engine, nullptr);
  EXPECT_EQ(engine->getDeviceName(), "CPU");
  EXPECT_TRUE(engine->getCompiledModel().get_property(ov::enable_profiling));

  auto& req = engine->getRequest();
  ov::Tensor in_tensor = req.get_input_tensor();
  float* in_data = in_tensor.data<float>();
  in_data[0] = -2.5f;
  in_data[1] = 0.0f;
  in_data[2] = 1.5f;
  in_data[3] = 4.0f;
  req.infer();

  const float* out_data = req.get_output_tensor().data<float>();
  EXPECT_FLOAT_EQ(out_data[0], 0.0f);
  EXPECT_FLOAT_EQ(out_data[1], 0.0f);
  EXPECT_FLOAT_EQ(out_data[2], 1.5f);
  EXPECT_FLOAT_EQ(out_data[3], 4.0f);

  std::filesystem::remove_all(cache_dir);
}

TEST(Phase1RuntimeTest, PrepareForDeviceNpuTopKSplitInMemory)
{
  auto param = std::make_shared<ov::op::v0::Parameter>(ov::element::f32, ov::Shape{ 1, 8 });
  auto relu = std::make_shared<ov::op::v0::Relu>(param);
  auto k = ov::op::v0::Constant::create(ov::element::i32, ov::Shape{}, { 2 });
  auto topk = std::make_shared<ov::op::v11::TopK>(relu, k, 1, ov::op::v11::TopK::Mode::MAX,
                                                  ov::op::v11::TopK::SortType::SORT_VALUES);
  auto result = std::make_shared<ov::op::v0::Result>(topk->output(0));
  auto ov_model = std::make_shared<ov::Model>(ov::ResultVector{ result }, ov::ParameterVector{ param }, "topk_test");

  auto model = std::make_shared<AspectRatioTestModel>(8, 1);
  model->setOvModel(ov_model);

  EXPECT_EQ(model->prepareForDevice("CPU"), "CPU");
  EXPECT_EQ(model->prepareForDevice("HETERO:NPU,CPU"), "HETERO:NPU,CPU");
  EXPECT_EQ(model->prepareForDevice("NPU"), "HETERO:NPU,CPU");

  EXPECT_EQ(param->get_rt_info().at("affinity").as<std::string>(), "NPU");
  EXPECT_EQ(relu->get_rt_info().at("affinity").as<std::string>(), "NPU");
  EXPECT_EQ(topk->get_rt_info().at("affinity").as<std::string>(), "CPU");
  EXPECT_EQ(result->get_rt_info().at("affinity").as<std::string>(), "CPU");
}

TEST(Phase1RuntimeTest, Yolo26DetectionFetchResultsSyntheticTensor)
{
  const std::string label_path = "/tmp/test_yolo26_labels.txt";
  {
    std::ofstream out(label_path);
    out << "person\ncar\nbicycle\n";
  }

  // Output shape [1, 3, 6]: x1, y1, x2, y2, confidence, class_id
  const std::vector<float> det_values = {
    10.0f,  20.0f,  50.0f,  80.0f,  0.90f, 0.0f,  // person, above threshold
    5.0f,   5.0f,   15.0f,  15.0f,  0.20f, 1.0f,  // car, below threshold -> filtered out
    -10.0f, 100.0f, 300.0f, 250.0f, 0.75f, 2.0f,  // bicycle, out-of-bounds -> clamped
  };
  auto param = std::make_shared<ov::op::v0::Parameter>(ov::element::f32, ov::Shape{ 1, 1 });
  auto dets = ov::op::v0::Constant::create(ov::element::f32, ov::Shape{ 1, 3, 6 }, det_values);
  auto result = std::make_shared<ov::op::v0::Result>(dets);
  auto ov_model = std::make_shared<ov::Model>(ov::ResultVector{ result }, ov::ParameterVector{ param }, "yolo26_synth");

  auto model = std::make_shared<SyntheticYolo26Model>(label_path, ov_model, cv::Size(200, 150), 2.0f, 1.0f);
  std::remove(label_path.c_str());

  Engines::EngineManager manager;
  auto engine = manager.createEngine("CPU", model);
  engine->getRequest().infer();

  std::vector<openvino_wrapper_lib::ObjectDetectionResult> results;
  ASSERT_TRUE(model->fetchResults(engine, results, 0.5f, true));
  ASSERT_EQ(results.size(), 2u);

  EXPECT_EQ(results[0].getLabel(), "person");
  EXPECT_FLOAT_EQ(results[0].getConfidence(), 0.90f);
  EXPECT_EQ(results[0].getLocation(), cv::Rect(20, 20, 80, 60));

  EXPECT_EQ(results[1].getLabel(), "bicycle");
  EXPECT_FLOAT_EQ(results[1].getConfidence(), 0.75f);
  EXPECT_EQ(results[1].getLocation(), cv::Rect(0, 100, 200, 50));
}

TEST(Phase1RuntimeTest, ObjectDetectionResultFilterExpressions)
{
  using Result = openvino_wrapper_lib::ObjectDetectionResult;
  Result r1(cv::Rect(0, 0, 10, 10));
  r1.setLabel("person");
  r1.setConfidence(0.85f);

  Result r2(cv::Rect(10, 10, 20, 20));
  r2.setLabel("person");
  r2.setConfidence(0.30f);

  Result r3(cv::Rect(20, 20, 30, 30));
  r3.setLabel("car");
  r3.setConfidence(0.95f);

  std::vector<Result> inputs = { r1, r2, r3 };

  openvino_wrapper_lib::ObjectDetectionResultFilter filter;
  filter.init();
  filter.acceptResults(inputs);

  filter.acceptFilterConditions("label==person&&confidence>0.5");
  auto rois = filter.getFilteredLocations();
  ASSERT_EQ(rois.size(), 1u);
  EXPECT_EQ(rois[0], cv::Rect(0, 0, 10, 10));

  filter.acceptFilterConditions("label==car||confidence<0.4");
  rois = filter.getFilteredLocations();
  ASSERT_EQ(rois.size(), 2u);
  EXPECT_EQ(rois[0], cv::Rect(10, 10, 20, 20));
  EXPECT_EQ(rois[1], cv::Rect(20, 20, 30, 30));

  filter.acceptFilterConditions("");
  rois = filter.getFilteredLocations();
  EXPECT_EQ(rois.size(), 3u);
}

int main(int argc, char* argv[])
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
