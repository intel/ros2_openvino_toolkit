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
 * @brief a header file with logging facility for common samples
 * @file slog.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__SLOG_HPP_
#define OPENVINO_WRAPPER_LIB__SLOG_HPP_

#pragma once

#include <rcutils/logging_macros.h>
#include <sstream>
#include <string>

namespace slog
{
enum class Level
{
  DEBUG = RCUTILS_LOG_SEVERITY_DEBUG,
  INFO = RCUTILS_LOG_SEVERITY_INFO,
  WARN = RCUTILS_LOG_SEVERITY_WARN,
  ERROR = RCUTILS_LOG_SEVERITY_ERROR,
};

/**
 * @class LogStreamEndLine
 * @brief End-of-line sentinel that flushes the buffered log line to rcutils.
 */
class LogStreamEndLine
{
};

static constexpr LogStreamEndLine endl;

/**
 * @class LogStream
 * @brief Stream-style logger backed by ROS 2 rcutils logging ("openvino_toolkit").
 */
class LogStream
{
  Level level_;

  static std::ostringstream& buffer()
  {
    thread_local std::ostringstream oss;
    return oss;
  }

public:
  explicit LogStream(Level level) : level_(level)
  {
  }

  template <class T>
  LogStream& operator<<(const T& arg)
  {
    if (rcutils_logging_logger_is_enabled_for("openvino_toolkit", static_cast<int>(level_))) {
      buffer() << arg;
    }
    return *this;
  }

  LogStream& operator<<(const LogStreamEndLine&)
  {
    if (rcutils_logging_logger_is_enabled_for("openvino_toolkit", static_cast<int>(level_))) {
      const std::string msg = buffer().str();
      buffer().str("");
      buffer().clear();
      switch (level_) {
        case Level::DEBUG:
          RCUTILS_LOG_DEBUG_NAMED("openvino_toolkit", "%s", msg.c_str());
          break;
        case Level::INFO:
          RCUTILS_LOG_INFO_NAMED("openvino_toolkit", "%s", msg.c_str());
          break;
        case Level::WARN:
          RCUTILS_LOG_WARN_NAMED("openvino_toolkit", "%s", msg.c_str());
          break;
        case Level::ERROR:
          RCUTILS_LOG_ERROR_NAMED("openvino_toolkit", "%s", msg.c_str());
          break;
      }
    } else {
      buffer().str("");
      buffer().clear();
    }
    return *this;
  }
};

static LogStream debug(Level::DEBUG);
static LogStream info(Level::INFO);
static LogStream warn(Level::WARN);
static LogStream err(Level::ERROR);

}  // namespace slog
#endif  // OPENVINO_WRAPPER_LIB__SLOG_HPP_
