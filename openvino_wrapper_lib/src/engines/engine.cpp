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
#include "openvino_wrapper_lib/engines/engine.hpp"
#include "openvino_wrapper_lib/slog.hpp"
#include <algorithm>

Engines::Engine::Engine(ov::InferRequest& request) : requests_{ request }
{
  initFreePool();
}

Engines::Engine::Engine(ov::InferRequest& request, const ov::CompiledModel& compiled_model,
                        const std::string& requested_device)
  : requests_{ request }, compiled_model_(compiled_model), requested_device_(requested_device)
{
  initFreePool();
}

Engines::Engine::Engine(const ov::CompiledModel& compiled_model, const std::string& requested_device,
                        size_t num_requests)
  : compiled_model_(compiled_model), requested_device_(requested_device)
{
  const size_t count = std::max<size_t>(1, num_requests);
  requests_.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    requests_.push_back(compiled_model_.create_infer_request());
  }
  initFreePool();
}

void Engines::Engine::initFreePool()
{
  for (size_t i = 0; i < requests_.size(); ++i) {
    free_indices_.push(i);
  }
}

size_t Engines::Engine::getOptimalNumberOfRequests() const
{
  try {
    const uint32_t optimal = compiled_model_.get_property(ov::optimal_number_of_infer_requests);
    return optimal > 0 ? static_cast<size_t>(optimal) : 1u;
  } catch (const std::exception&) {
    return 1u;
  }
}

size_t Engines::Engine::acquireRequestIndex()
{
  std::unique_lock<std::mutex> lock(pool_mutex_);
  pool_cv_.wait(lock, [this]() { return !free_indices_.empty(); });
  const size_t idx = free_indices_.front();
  free_indices_.pop();
  return idx;
}

void Engines::Engine::releaseRequestIndex(size_t index)
{
  {
    std::lock_guard<std::mutex> lock(pool_mutex_);
    free_indices_.push(index);
  }
  pool_cv_.notify_one();
}

std::string Engines::Engine::getDeviceName() const
{
  try {
    std::string devices;
    for (const auto& device : compiled_model_.get_property(ov::execution_devices)) {
      devices += (devices.empty() ? "" : ",") + device;
    }
    if (!devices.empty()) {
      return devices;
    }
  } catch (const std::exception&) {
    // plugin doesn't report execution devices, use the requested one
  }
  return requested_device_;
}
