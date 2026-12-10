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

#include "openvino_wrapper_lib/utils/path_resolver.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdlib>
#include <filesystem>
#include <regex>
#include <string>

namespace
{
std::string expandTilde(const std::string& path)
{
  if (path.empty() || path[0] != '~') {
    return path;
  }
  if (path.size() > 1 && path[1] != '/') {
    return path;
  }
  const char* home = std::getenv("HOME");
  if (home == nullptr || *home == '\0') {
    return path;
  }
  return std::string(home) + path.substr(1);
}

void replaceAll(std::string& str, const std::string& from, const std::string& to)
{
  if (from.empty()) {
    return;
  }
  size_t pos = 0;
  while ((pos = str.find(from, pos)) != std::string::npos) {
    str.replace(pos, from.length(), to);
    pos += to.length();
  }
}

std::string expandEnvVars(const std::string& input)
{
  static const std::regex kEnvRegex(R"(\$\{([A-Za-z_][A-Za-z0-9_]*)\})");
  std::string result;
  std::sregex_iterator it(input.begin(), input.end(), kEnvRegex);
  std::sregex_iterator end;
  size_t last_pos = 0;
  for (; it != end; ++it) {
    result.append(input, last_pos, static_cast<size_t>(it->position()) - last_pos);
    const std::string var_name = (*it)[1].str();
    const char* val = std::getenv(var_name.c_str());
    if (val != nullptr) {
      result.append(val);
    } else {
      result.append(it->str());
    }
    last_pos = static_cast<size_t>(it->position() + it->length());
  }
  result.append(input, last_pos, std::string::npos);
  return result;
}
}  // namespace

namespace openvino_wrapper_lib
{
std::string getToolkitDir()
{
  const char* env_dir = std::getenv("OPENVINO_TOOLKIT_DIR");
  if (env_dir != nullptr && *env_dir != '\0') {
    return std::filesystem::weakly_canonical(expandTilde(env_dir)).string();
  }

  std::string xdg_data;
  const char* xdg_env = std::getenv("XDG_DATA_HOME");
  if (xdg_env != nullptr && *xdg_env != '\0') {
    xdg_data = xdg_env;
  } else {
    const char* home = std::getenv("HOME");
    xdg_data = std::string(home != nullptr ? home : "") + "/.local/share";
  }
  const std::string xdg_dir = xdg_data + "/openvino_toolkit";

  for (const std::string& candidate : { xdg_dir, std::string("/opt/openvino_toolkit") }) {
    std::error_code ec;
    if (std::filesystem::is_directory(std::filesystem::path(candidate) / "models", ec)) {
      return candidate;
    }
  }
  return xdg_dir;
}

std::string resolvePath(const std::string& raw_path)
{
  if (raw_path.empty()) {
    return raw_path;
  }

  std::string resolved = expandEnvVars(raw_path);

  if (resolved.find("<OPENVINO_NODE_SHARE>") != std::string::npos) {
    replaceAll(resolved, "<OPENVINO_NODE_SHARE>", getToolkitDir());
  }

  if (resolved.find("<OPENVINO_DATA>") != std::string::npos) {
    try {
      const std::string data_dir = ament_index_cpp::get_package_share_directory("openvino_node") + "/data";
      replaceAll(resolved, "<OPENVINO_DATA>", data_dir);
    } catch (const std::exception&) {
      // Leave placeholder unchanged if openvino_node is not installed in the current environment.
    }
  }

  const std::string kPkgPrefix = "package://";
  if (resolved.rfind(kPkgPrefix, 0) == 0) {
    const std::string rest = resolved.substr(kPkgPrefix.size());
    const size_t slash = rest.find('/');
    const std::string pkg_name = (slash == std::string::npos) ? rest : rest.substr(0, slash);
    const std::string rel_path = (slash == std::string::npos) ? "" : rest.substr(slash);
    if (!pkg_name.empty()) {
      const std::string share_dir = ament_index_cpp::get_package_share_directory(pkg_name);
      resolved = share_dir + rel_path;
    }
  }

  return expandTilde(resolved);
}
}  // namespace openvino_wrapper_lib
