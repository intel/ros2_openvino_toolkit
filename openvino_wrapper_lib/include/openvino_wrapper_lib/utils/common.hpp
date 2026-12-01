// Copyright (C) 2018-2019 Intel Corporation
// SPDX-License-Identifier: Apache-2.0
//

/**
 * @brief a header file with common functionality
 * @file common.hpp
 */

#pragma once

#include <stdexcept>
#include <string>

#include <openvino/openvino.hpp>

static inline ov::Layout getLayoutFromShape(const ov::Shape& shape)
{
  if (shape.size() == 2) {
    return "NC";
  } else if (shape.size() == 3) {
    return (shape[0] >= 1 && shape[0] <= 4) ? "CHW" : "HWC";
  } else if (shape.size() == 4) {
    return (shape[1] >= 1 && shape[1] <= 4) ? "NCHW" : "NHWC";
  } else {
    throw std::runtime_error("Unsupported " + std::to_string(shape.size()) + "D shape");
  }
}
