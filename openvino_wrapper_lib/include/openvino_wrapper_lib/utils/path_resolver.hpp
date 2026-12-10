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

/**
 * @brief C++ path and placeholder resolution utilities for YAML/ROS configurations.
 * @file path_resolver.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__UTILS__PATH_RESOLVER_HPP_
#define OPENVINO_WRAPPER_LIB__UTILS__PATH_RESOLVER_HPP_

#include <string>

namespace openvino_wrapper_lib
{
/**
 * @brief Return the directory holding the OpenVINO models folder.
 *
 * Lookup order (matching launch_helpers.py):
 *   1. $OPENVINO_TOOLKIT_DIR
 *   2. $XDG_DATA_HOME/openvino_toolkit (default ~/.local/share/openvino_toolkit)
 *   3. /opt/openvino_toolkit
 * Returns the first candidate containing a "models" subdirectory, or the XDG location if none exists.
 */
std::string getToolkitDir();

/**
 * @brief Resolve placeholders, package:// URIs, environment variables, and leading "~/" in a path.
 *
 * Supported tokens:
 *   - <OPENVINO_NODE_SHARE>  -> getToolkitDir()
 *   - <OPENVINO_DATA>        -> <openvino_node share>/data
 *   - package://<pkg>/<path> -> <pkg share>/<path>
 *   - ${ENV_VAR}             -> getenv("ENV_VAR") if set
 *   - ~/...                  -> $HOME/...
 */
std::string resolvePath(const std::string& raw_path);
}  // namespace openvino_wrapper_lib

#endif  // OPENVINO_WRAPPER_LIB__UTILS__PATH_RESOLVER_HPP_
