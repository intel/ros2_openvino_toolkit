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
 * \brief Composable LifecycleNode wrapping OpenVINO pipelines with native ROS 2 parameters.
 * \file pipeline_composite.cpp
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <openvino_param_lib/param_manager.hpp>

#include <algorithm>
#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "openvino_wrapper_lib/pipeline.hpp"
#include "openvino_wrapper_lib/pipeline_manager.hpp"
#include "openvino_wrapper_lib/slog.hpp"
#include "openvino_wrapper_lib/utils/path_resolver.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class ComposablePipeline : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit ComposablePipeline(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions())
    : rclcpp_lifecycle::LifecycleNode("composable_pipeline", node_options)
  {
    declare_parameter<std::string>("config_path", "");
    declare_parameter<std::string>("device", "");
    declare_parameter<std::string>("cache_dir", "");
    declare_parameter<std::string>("camera_topic", "");
    declare_parameter<bool>("headless", false);
  }

  ~ComposablePipeline() override
  {
    stopExecution();
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override
  {
    const std::string raw_config = get_parameter("config_path").as_string();
    const std::string config_path = openvino_wrapper_lib::resolvePath(raw_config);
    if (config_path.empty()) {
      RCLCPP_ERROR(get_logger(), "Parameter 'config_path' must be set before configuring ComposablePipeline.");
      return CallbackReturn::FAILURE;
    }

    const std::string device_override = get_parameter("device").as_string();
    const std::string cache_dir_override = get_parameter("cache_dir").as_string();
    const std::string camera_topic_override = get_parameter("camera_topic").as_string();
    const bool headless = get_parameter("headless").as_bool();

    try {
      RCLCPP_INFO(get_logger(), "Configuring ComposablePipeline with config: %s", config_path.c_str());
      param_manager_ = Params::ParamManager();
      param_manager_.parse(config_path);

      auto common = param_manager_.getCommon();
      if (!cache_dir_override.empty()) {
        common.cache_dir = cache_dir_override;
      }
      if (!camera_topic_override.empty()) {
        common.camera_topic = camera_topic_override;
      }

      auto pipelines = param_manager_.getPipelines();
      if (pipelines.empty()) {
        RCLCPP_ERROR(get_logger(), "No pipelines found in config: %s", config_path.c_str());
        return CallbackReturn::FAILURE;
      }

      io_node_ = rclcpp::Node::make_shared(std::string(get_name()) + "_io", get_namespace());
      pipeline_manager_ = std::make_unique<PipelineManager>();

      for (auto& p : pipelines) {
        if (!device_override.empty()) {
          for (auto& infer : p.infers) {
            infer.engine = device_override;
          }
        }
        if (headless) {
          auto is_gui = [](const std::string& out) { return out == "ImageWindow" || out == "RViz"; };
          p.outputs.erase(std::remove_if(p.outputs.begin(), p.outputs.end(), is_gui), p.outputs.end());
          for (auto it = p.connects.begin(); it != p.connects.end();) {
            if (is_gui(it->second)) {
              it = p.connects.erase(it);
            } else {
              ++it;
            }
          }
        }
        if (pipeline_manager_->createPipeline(p, io_node_, &common) == nullptr) {
          RCLCPP_ERROR(get_logger(), "Failed to create pipeline '%s'.", p.name.c_str());
          return CallbackReturn::FAILURE;
        }
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Exception during on_configure: %s", e.what());
      return CallbackReturn::FAILURE;
    }

    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override
  {
    if (pipeline_manager_ == nullptr) {
      RCLCPP_ERROR(get_logger(), "Cannot activate: pipeline manager is not configured.");
      return CallbackReturn::FAILURE;
    }

    io_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    if (io_node_ != nullptr) {
      io_executor_->add_node(io_node_);
    }
    io_spinning_.store(true);
    io_spin_thread_ = std::thread([this]() {
      while (io_spinning_.load() && rclcpp::ok()) {
        io_executor_->spin_some(std::chrono::milliseconds(10));
      }
    });

    pipeline_manager_->runAll();
    RCLCPP_INFO(get_logger(), "ComposablePipeline activated.");
    return LifecycleNode::on_activate(state);
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override
  {
    stopExecution();
    RCLCPP_INFO(get_logger(), "ComposablePipeline deactivated.");
    return LifecycleNode::on_deactivate(state);
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override
  {
    stopExecution();
    pipeline_manager_.reset();
    io_node_.reset();
    RCLCPP_INFO(get_logger(), "ComposablePipeline cleaned up.");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override
  {
    stopExecution();
    pipeline_manager_.reset();
    io_node_.reset();
    return CallbackReturn::SUCCESS;
  }

private:
  void stopExecution()
  {
    if (pipeline_manager_ != nullptr) {
      pipeline_manager_->stopAll();
      pipeline_manager_->joinAll();
    }
    io_spinning_.store(false);
    if (io_spin_thread_.joinable()) {
      io_spin_thread_.join();
    }
    if (io_executor_ != nullptr && io_node_ != nullptr) {
      io_executor_->remove_node(io_node_);
    }
    io_executor_.reset();
  }

  Params::ParamManager param_manager_;
  std::unique_ptr<PipelineManager> pipeline_manager_;
  rclcpp::Node::SharedPtr io_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> io_executor_;
  std::atomic<bool> io_spinning_{ false };
  std::thread io_spin_thread_;
};

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ComposablePipeline)
