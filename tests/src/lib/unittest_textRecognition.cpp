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

#include <rclcpp/rclcpp.hpp>
#include <gtest/gtest.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ament_index_cpp/get_resource.hpp>
#include <object_msgs/srv/recognize_text.hpp>
#include <openvino_param_lib/param_manager.hpp>

#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "openvino_wrapper_lib/inferences/text_recognition.hpp"
#include "openvino_wrapper_lib/pipeline.hpp"
#include "openvino_wrapper_lib/pipeline_manager.hpp"
#include "openvino_wrapper_lib/pipeline_params.hpp"

namespace
{
// Path of a copy of the installed test YAML with the placeholders resolved by the launch helper.
std::string getConfigPath(const std::string& config_file)
{
  std::string content;
  std::string prefix_path;
  ament_index_cpp::get_resource("packages", "openvino_test", content, &prefix_path);
  const std::string original = prefix_path + "/share/openvino_test/param/" + config_file;

  const std::string launch_dir = ament_index_cpp::get_package_share_directory("openvino_node") + "/launch";
  const std::string cmd = "python3 -c \"import sys; sys.path.insert(0, '" + launch_dir +
                          "'); import launch_helpers; print(launch_helpers.resolve_yaml_paths('" + config_file +
                          "', 'openvino_test'))\" 2>/dev/null";
  FILE* pipe = popen(cmd.c_str(), "r");
  if (pipe == nullptr) {
    return original;
  }
  std::string resolved;
  char line[4096];
  while (fgets(line, sizeof(line), pipe) != nullptr) {
    resolved = line;
  }
  pclose(pipe);
  while (!resolved.empty() && (resolved.back() == '\n' || resolved.back() == '\r')) {
    resolved.pop_back();
  }
  return resolved.empty() ? original : resolved;
}

class TextRecognitionTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const std::string config_file = getConfigPath("pipeline_ocr_test.yaml");
    Params::ParamManager::getInstance().parse(config_file);
    for (const auto& p : Params::ParamManager::getInstance().getPipelines()) {
      for (const auto& infer : p.infers) {
        for (const auto& path : { infer.model, infer.detection_model }) {
          if (!path.empty() && !std::ifstream(path).good()) {
            missing_model_ = path;
            return;
          }
        }
      }
    }
    auto node = rclcpp::Node::make_shared("text_recognition_test");
    for (const auto& p : Params::ParamManager::getInstance().getPipelines()) {
      if (p.name == "ocr_test" || p.name == "ocr_line_test") {
        PipelineManager::getInstance().createPipeline(p, node);
      }
    }
  }

  void SetUp() override
  {
    if (!missing_model_.empty()) {
      GTEST_SKIP() << "Model not found, export it first with export_ppocr.sh: " << missing_model_;
    }
  }

  // Run the pipeline once on the test image, reading only the given regions when there are any.
  static object_msgs::msg::TextsStamped run(const std::string& name, const std::vector<cv::Rect>& regions = {})
  {
    auto pipeline = PipelineManager::getInstance().getPipelines()[name].pipeline;
    auto ocr = std::dynamic_pointer_cast<openvino_wrapper_lib::TextRecognition>(
        pipeline->getInference(kInferType_TextRecognition));
    EXPECT_NE(ocr, nullptr);
    ocr->setRegions(regions);
    pipeline->runOnce();
    auto response = std::make_shared<object_msgs::srv::RecognizeText::Response>();
    auto output = pipeline->getOutputHandle().at(kOutputType_RosService);
    output->setServiceResponse(response);
    output->clearData();
    return response->texts;
  }

  static std::vector<std::string> texts(const object_msgs::msg::TextsStamped& msg)
  {
    std::vector<std::string> result;
    for (const auto& text : msg.texts) {
      result.push_back(text.text);
    }
    return result;
  }

  static inline std::string missing_model_;
};
}  // namespace

TEST_F(TextRecognitionTest, readsWholeImageInReadingOrder)
{
  const auto msg = run("ocr_test");
  const std::vector<std::string> expected = { "SHELF-A12", "Lagerfach Größe 3", "Zone B / Bin 0042", "PALLET 7781" };
  ASSERT_EQ(texts(msg), expected);

  for (const auto& text : msg.texts) {
    EXPECT_GT(text.confidence, 0.9) << text.text;
    EXPECT_EQ(text.source_roi.x_offset, 0u);
    EXPECT_EQ(text.source_roi.width, 800u);
    EXPECT_EQ(text.source_roi.height, 450u);
    for (const auto& corner : text.polygon) {
      EXPECT_GE(corner.x, text.roi.x_offset);
      EXPECT_LE(corner.x, text.roi.x_offset + text.roi.width);
    }
  }
  // The pallet tag is rotated by 12 degrees: its top edge rises from left to right.
  const auto& tag = msg.texts.back().polygon;
  EXPECT_LT(tag[1].y + 40, tag[0].y);
}

TEST_F(TextRecognitionTest, readsOnlyRequestedRegions)
{
  const cv::Rect tag_region(470, 280, 330, 170);
  const auto msg = run("ocr_test", { tag_region });
  ASSERT_EQ(texts(msg), std::vector<std::string>{ "PALLET 7781" });

  const auto& text = msg.texts[0];
  EXPECT_EQ(text.source_roi.x_offset, 470u);
  EXPECT_EQ(text.source_roi.y_offset, 280u);
  EXPECT_EQ(text.source_roi.width, 330u);
  // Coordinates are in the image, not in the region.
  EXPECT_GE(text.roi.x_offset, 470u);
  EXPECT_GE(text.roi.y_offset, 280u);

  // The regions apply to one run only.
  EXPECT_EQ(run("ocr_test").texts.size(), 4u);
}

TEST_F(TextRecognitionTest, readsRegionAsOneLineWithoutDetectionModel)
{
  const cv::Rect line_region(45, 55, 350, 75);
  const auto msg = run("ocr_line_test", { line_region });
  ASSERT_EQ(texts(msg), std::vector<std::string>{ "SHELF-A12" });
  EXPECT_EQ(msg.texts[0].roi.x_offset, 45u);
  EXPECT_EQ(msg.texts[0].roi.width, 350u);
}

int main(int argc, char* argv[])
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
