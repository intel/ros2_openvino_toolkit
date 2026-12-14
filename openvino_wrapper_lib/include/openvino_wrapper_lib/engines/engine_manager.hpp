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
 * @brief A header file with declaration for NetworkEngine class
 * @file engine.h
 */
#ifndef OPENVINO_WRAPPER_LIB__ENGINES__ENGINE_MANAGER_HPP_
#define OPENVINO_WRAPPER_LIB__ENGINES__ENGINE_MANAGER_HPP_

#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <openvino_param_lib/param_manager.hpp>
#include "openvino_wrapper_lib/models/base_model.hpp"
#include "openvino_wrapper_lib/engines/engine.hpp"
#include "openvino/openvino.hpp"

namespace Engines
{
/**
 * @class EngineManager
 * @brief This class owns a shared ov::Core instance and creates/manages OpenVINO inference engines.
 */
class EngineManager
{
public:
  EngineManager() : core_(sharedCore())
  {
  }

  /**
   * @brief Access the process-wide shared OpenVINO Core instance.
   */
  static ov::Core& sharedCore();

  /**
   * @brief Access the shared OpenVINO Core instance used by this manager.
   */
  ov::Core& getCore()
  {
    return core_;
  }

  const ov::Core& getCore() const
  {
    return core_;
  }

  /**
   * @brief Read an OpenVINO model using the shared ov::Core instance.
   */
  std::shared_ptr<ov::Model> readModel(const std::string& model_path) const;

  /**
   * @brief Query the list of available OpenVINO devices from the shared ov::Core.
   */
  std::vector<std::string> getAvailableDevices() const;

  /**
   * @brief Query the human-readable full device name for a device, or empty string if unavailable.
   */
  std::string getDeviceFullName(const std::string& device) const;

  /**
   * @brief Check whether a requested device string is available (virtual devices AUTO/MULTI/HETERO/BATCH
   * are treated as valid and delegated to OpenVINO).
   */
  bool isDeviceAvailable(const std::string& device) const;

  /**
   * @brief Log all available OpenVINO devices and their full names (once per EngineManager instance).
   */
  void logAvailableDevices() const;

  /**
   * @brief Build an OpenVINO ov::AnyMap from common and per-inference YAML parameters.
   */
  static ov::AnyMap buildCompileProperties(const Params::ParamManager::CommonRawData& common,
                                           const Params::ParamManager::InferenceRawData& infer);

  /**
   * @brief Create OpenVINO Engine instance by given device name, model, and optional compile properties.
   * @return The shared pointer of created Engine instance.
   */
  std::shared_ptr<Engine> createEngine(const std::string& device, const std::shared_ptr<Models::BaseModel>& model,
                                       const ov::AnyMap& properties = {});

private:
  ov::Core& core_;
  mutable std::once_flag devices_logged_flag_;
};
}  // namespace Engines

#endif  // OPENVINO_WRAPPER_LIB__ENGINES__ENGINE_MANAGER_HPP_
