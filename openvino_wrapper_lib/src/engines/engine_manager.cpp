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
 * @brief a header file with definition of Engine class
 * @file engine.cpp
 */
#include "openvino_wrapper_lib/engines/engine_manager.hpp"
#include "openvino_wrapper_lib/engines/engine.hpp"
#include "openvino_wrapper_lib/slog.hpp"
#include "openvino_wrapper_lib/models/base_model.hpp"
#include <algorithm>
#include <cctype>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#include <openvino_param_lib/param_manager.hpp>
#include <openvino/openvino.hpp>

namespace
{
std::string toUpper(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return value;
}

bool parseBool(const std::string& value)
{
  const std::string upper = toUpper(value);
  return upper == "TRUE" || upper == "YES" || upper == "1" || upper == "ON";
}

bool isVirtualDevice(const std::string& device)
{
  static const std::vector<std::string> kVirtualPrefixes = { "AUTO", "MULTI", "HETERO", "BATCH" };
  for (const auto& prefix : kVirtualPrefixes) {
    if (device == prefix || device.rfind(prefix + ":", 0) == 0) {
      return true;
    }
  }
  return false;
}

void applyProperty(ov::AnyMap& target, const std::string& key, const std::string& value)
{
  if (key.empty() || value.empty()) {
    return;
  }
  const std::string upper_key = toUpper(key);
  const std::string upper_val = toUpper(value);

  if (upper_key == "CACHE_DIR") {
    target.insert_or_assign(ov::cache_dir.name(), ov::Any(value));
  } else if (upper_key == "PERFORMANCE_MODE" || upper_key == "PERFORMANCE_HINT") {
    if (upper_val == "LATENCY") {
      target.insert_or_assign(ov::hint::performance_mode.name(), ov::Any(ov::hint::PerformanceMode::LATENCY));
    } else if (upper_val == "THROUGHPUT") {
      target.insert_or_assign(ov::hint::performance_mode.name(), ov::Any(ov::hint::PerformanceMode::THROUGHPUT));
    } else if (upper_val == "CUMULATIVE_THROUGHPUT") {
      target.insert_or_assign(ov::hint::performance_mode.name(),
                              ov::Any(ov::hint::PerformanceMode::CUMULATIVE_THROUGHPUT));
    } else {
      slog::warn << "Unknown performance_mode value '" << value << "', passing raw string to OpenVINO." << slog::endl;
      target.insert_or_assign(ov::hint::performance_mode.name(), ov::Any(value));
    }
  } else if (upper_key == "EXECUTION_MODE" || upper_key == "EXECUTION_MODE_HINT") {
    if (upper_val == "PERFORMANCE") {
      target.insert_or_assign(ov::hint::execution_mode.name(), ov::Any(ov::hint::ExecutionMode::PERFORMANCE));
    } else if (upper_val == "ACCURACY") {
      target.insert_or_assign(ov::hint::execution_mode.name(), ov::Any(ov::hint::ExecutionMode::ACCURACY));
    } else {
      slog::warn << "Unknown execution_mode value '" << value << "', passing raw string to OpenVINO." << slog::endl;
      target.insert_or_assign(ov::hint::execution_mode.name(), ov::Any(value));
    }
  } else if (upper_key == "INFERENCE_PRECISION" || upper_key == "INFERENCE_PRECISION_HINT") {
    target.insert_or_assign(ov::hint::inference_precision.name(), ov::Any(ov::element::Type(value)));
  } else if (upper_key == "NUM_STREAMS") {
    if (upper_val == "AUTO") {
      target.insert_or_assign(ov::num_streams.name(), ov::Any(ov::streams::AUTO));
    } else if (upper_val == "NUMA") {
      target.insert_or_assign(ov::num_streams.name(), ov::Any(ov::streams::NUMA));
    } else {
      target.insert_or_assign(ov::num_streams.name(), ov::Any(ov::streams::Num(std::stoi(value))));
    }
  } else if (upper_key == "INFERENCE_NUM_THREADS") {
    target.insert_or_assign(ov::inference_num_threads.name(), ov::Any(std::stoi(value)));
  } else if (upper_key == "NUM_REQUESTS" || upper_key == "PERFORMANCE_HINT_NUM_REQUESTS") {
    target.insert_or_assign(ov::hint::num_requests.name(), ov::Any(static_cast<uint32_t>(std::stoul(value))));
  } else if (upper_key == "ENABLE_PROFILING" || upper_key == "PERF_COUNT") {
    target.insert_or_assign(ov::enable_profiling.name(), ov::Any(parseBool(value)));
  } else {
    target.insert_or_assign(key, ov::Any(value));
  }
}
}  // namespace

ov::Core& Engines::EngineManager::sharedCore()
{
  static ov::Core core;
  return core;
}

std::shared_ptr<ov::Model> Engines::EngineManager::readModel(const std::string& model_path) const
{
  return core_.read_model(model_path);
}

std::vector<std::string> Engines::EngineManager::getAvailableDevices() const
{
  return core_.get_available_devices();
}

std::string Engines::EngineManager::getDeviceFullName(const std::string& device) const
{
  try {
    return core_.get_property(device, ov::device::full_name);
  } catch (const std::exception&) {
    return "";
  }
}

bool Engines::EngineManager::isDeviceAvailable(const std::string& device) const
{
  if (device.empty()) {
    return false;
  }
  if (isVirtualDevice(device)) {
    return true;
  }
  const auto available = getAvailableDevices();
  return std::any_of(available.begin(), available.end(),
                     [&device](const std::string& dev) { return dev == device || dev.rfind(device + ".", 0) == 0; });
}

void Engines::EngineManager::logAvailableDevices() const
{
  std::call_once(devices_logged_flag_, [this]() {
    const auto devices = getAvailableDevices();
    if (devices.empty()) {
      slog::warn << "OpenVINO reported no available devices." << slog::endl;
      return;
    }
    slog::info << "Available OpenVINO devices (" << devices.size() << "):" << slog::endl;
    for (const auto& device : devices) {
      const std::string full_name = getDeviceFullName(device);
      if (full_name.empty()) {
        slog::info << "  - " << device << slog::endl;
      } else {
        slog::info << "  - " << device << ": " << full_name << slog::endl;
      }
    }
  });
}

ov::AnyMap Engines::EngineManager::buildCompileProperties(const Params::ParamManager::CommonRawData& common,
                                                          const Params::ParamManager::InferenceRawData& infer)
{
  ov::AnyMap properties;

  if (common.enable_performance_count) {
    properties.insert_or_assign(ov::enable_profiling.name(), ov::Any(true));
  }
  if (!common.cache_dir.empty()) {
    properties.insert_or_assign(ov::cache_dir.name(), ov::Any(common.cache_dir));
  }
  for (const auto& entry : common.ov_properties) {
    applyProperty(properties, entry.first, entry.second);
  }

  if (!infer.cache_dir.empty()) {
    properties.insert_or_assign(ov::cache_dir.name(), ov::Any(infer.cache_dir));
  }
  for (const auto& entry : infer.ov_properties) {
    applyProperty(properties, entry.first, entry.second);
  }

  return properties;
}

std::shared_ptr<Engines::Engine> Engines::EngineManager::createEngine(const std::string& device,
                                                                      const std::shared_ptr<Models::BaseModel>& model,
                                                                      const ov::AnyMap& properties)
{
  logAvailableDevices();

  // OpenVINO fails with "Unexpected node type found in model" when HETERO lists no devices.
  if (device == "HETERO") {
    throw std::logic_error(
        "The HETERO device needs the devices to split the model between, in order of priority, "
        "e.g. HETERO:GPU,CPU or HETERO:NPU,CPU");
  }

  if (!isDeviceAvailable(device)) {
    const auto available = getAvailableDevices();
    std::string available_str;
    for (const auto& dev : available) {
      available_str += (available_str.empty() ? "" : ", ") + dev;
    }
    slog::err << "Requested OpenVINO device '" << device << "' is not available. Available devices: ["
              << (available_str.empty() ? "none" : available_str) << "]" << slog::endl;
  }

  const std::string compile_device = model->prepareForDevice(device);
  ov::CompiledModel executable_network = core_.compile_model(model->getModel(), compile_device, properties);

  size_t pool_size = 1;
  auto mode_it = properties.find(ov::hint::performance_mode.name());
  if (mode_it != properties.end()) {
    try {
      const auto mode = mode_it->second.as<ov::hint::PerformanceMode>();
      if (mode == ov::hint::PerformanceMode::THROUGHPUT || mode == ov::hint::PerformanceMode::CUMULATIVE_THROUGHPUT) {
        pool_size = executable_network.get_property(ov::optimal_number_of_infer_requests);
      }
    } catch (const std::exception&) {
      // Keep default pool size of 1.
    }
  }
  auto req_it = properties.find(ov::hint::num_requests.name());
  if (req_it != properties.end()) {
    try {
      const uint32_t requested = req_it->second.as<uint32_t>();
      if (requested > 0) {
        pool_size = requested;
      }
    } catch (const std::exception&) {
      // Keep previously computed pool size.
    }
  }

  auto engine = std::make_shared<Engines::Engine>(executable_network, device, pool_size);
  slog::info << "Engine created: requested device=" << device << ", executing on=" << engine->getDeviceName()
             << ", request_pool_size=" << engine->getPoolSize() << slog::endl;
  return engine;
}
