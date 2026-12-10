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
 * @brief A header file with declaration for Inference Engine class
 * @file engine.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__ENGINES__ENGINE_HPP_
#define OPENVINO_WRAPPER_LIB__ENGINES__ENGINE_HPP_

#pragma once

#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <queue>
#include <string>
#include <vector>
#include "openvino_wrapper_lib/models/base_model.hpp"
#include "openvino/openvino.hpp"

namespace Engines
{
/**
 * @class Engine
 * @brief Manages the compiled model and a pool of OpenVINO InferRequest instances
 * for target compute hardware (CPU|GPU|NPU|AUTO|HETERO|MULTI).
 */
class Engine
{
public:
  /**
   * @brief Using an Inference Request to initialize the inference Engine.
   */
  explicit Engine(ov::InferRequest&);
  /**
   * @brief Initialize the engine from an inference request, keeping the compiled model
   * and the requested device so that the actually used device(s) can be queried.
   */
  Engine(ov::InferRequest&, const ov::CompiledModel&, const std::string& requested_device);
  /**
   * @brief Initialize the engine with a pool of num_requests ov::InferRequest instances
   * created from compiled_model.
   */
  Engine(const ov::CompiledModel& compiled_model, const std::string& requested_device, size_t num_requests);
  /**
   * @brief Get the device(s) this engine is executing on, e.g. "CPU", "GPU.0" or "NPU".
   * For virtual devices (AUTO/HETERO/MULTI) this reports the actual execution device(s).
   * Falls back to the requested device name if the plugin can't report it.
   */
  std::string getDeviceName() const;
  /**
   * @brief Query ov::optimal_number_of_infer_requests from the compiled model (defaults to 1).
   */
  size_t getOptimalNumberOfRequests() const;
  /**
   * @brief Return the number of InferRequest slots in this engine's pool.
   */
  size_t getPoolSize() const
  {
    return requests_.size();
  }
  /**
   * @brief Get the primary inference request (slot 0) for backwards compatibility.
   */
  inline ov::InferRequest& getRequest()
  {
    return requests_.at(0);
  }
  /**
   * @brief Get a specific inference request slot by index.
   */
  inline ov::InferRequest& getRequest(size_t index)
  {
    return requests_.at(index);
  }
  /**
   * @brief Acquire an idle inference request slot index from the pool (blocks until one is free).
   */
  size_t acquireRequestIndex();
  /**
   * @brief Release a previously acquired inference request slot index back to the pool.
   */
  void releaseRequestIndex(size_t index);
  /**
   * @brief Get the compiled model this instance holds.
   * @return The compiled model this instance holds.
   */
  inline const ov::CompiledModel& getCompiledModel() const
  {
    return compiled_model_;
  }
  /**
   * @brief Set a callback function for the primary infer request.
   * @param[in] callbackToSet A lambda function as callback function.
   * The callback function will be called when request is finished.
   */
  template <typename T>
  void setCompletionCallback(const T& callbackToSet)
  {
    requests_.at(0).set_callback(callbackToSet);
  }

private:
  void initFreePool();

  std::vector<ov::InferRequest> requests_;
  ov::CompiledModel compiled_model_;
  std::string requested_device_;
  std::mutex pool_mutex_;
  std::condition_variable pool_cv_;
  std::queue<size_t> free_indices_;
};
}  // namespace Engines

#endif  // OPENVINO_WRAPPER_LIB__ENGINES__ENGINE_HPP_
