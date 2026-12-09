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
 * @brief Header implementation of ModelInference<ModelT, ResultT> for external/downstream instantiations.
 * @file model_inference_impl.hpp
 */
#ifndef OPENVINO_WRAPPER_LIB__INFERENCES__MODEL_INFERENCE_IMPL_HPP_
#define OPENVINO_WRAPPER_LIB__INFERENCES__MODEL_INFERENCE_IMPL_HPP_

#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "openvino_wrapper_lib/inferences/model_inference.hpp"
#include "openvino_wrapper_lib/outputs/base_output.hpp"
#include "openvino_wrapper_lib/slog.hpp"

namespace openvino_wrapper_lib
{
namespace detail
{
template <typename OutputT, typename ResultT, typename = void>
struct HasTypedAccept : std::false_type
{
};

template <typename OutputT, typename ResultT>
struct HasTypedAccept<
    OutputT, ResultT,
    std::void_t<decltype(std::declval<OutputT&>().accept(std::declval<const std::vector<ResultT>&>()))>>
  : std::true_type
{
};
}  // namespace detail

template <typename ModelT, typename ResultT>
ModelInference<ModelT, ResultT>::ModelInference(double show_output_thresh) : show_output_thresh_(show_output_thresh)
{
}

template <typename ModelT, typename ResultT>
void ModelInference<ModelT, ResultT>::loadNetwork(std::shared_ptr<ModelT> network)
{
  slog::info << "Loading Network: " << network->getModelCategory() << slog::endl;
  valid_model_ = network;
  setMaxBatchSize(network->getMaxBatchSize());
}

template <typename ModelT, typename ResultT>
bool ModelInference<ModelT, ResultT>::enqueue(const cv::Mat& frame, const cv::Rect& input_frame_loc)
{
  if (valid_model_ == nullptr || getEngine() == nullptr) {
    throw std::logic_error("Model or Engine is not set correctly!");
  }

  if (enqueued_frames_ >= valid_model_->getMaxBatchSize()) {
    slog::warn << "Number of " << getName() << "input more than maximum(" << max_batch_size_
               << ") processed by inference" << slog::endl;
    return false;
  }

  if (!valid_model_->enqueue(getEngine(), frame, input_frame_loc)) {
    return false;
  }

  enqueued_frames_ += 1;
  return true;
}

template <typename ModelT, typename ResultT>
bool ModelInference<ModelT, ResultT>::fetchResults()
{
  if (!BaseInference::fetchResults()) {
    return false;
  }
  results_.clear();

  return valid_model_ != nullptr && valid_model_->fetchResults(getEngine(), results_, show_output_thresh_);
}

template <typename ModelT, typename ResultT>
int ModelInference<ModelT, ResultT>::getResultsLength() const
{
  return static_cast<int>(results_.size());
}

template <typename ModelT, typename ResultT>
const Result* ModelInference<ModelT, ResultT>::getLocationResult(int idx) const
{
  return &(results_[idx]);
}

template <typename ModelT, typename ResultT>
const std::string ModelInference<ModelT, ResultT>::getName() const
{
  return valid_model_->getModelCategory();
}

template <typename ModelT, typename ResultT>
void ModelInference<ModelT, ResultT>::observeOutput(const std::shared_ptr<Outputs::BaseOutput>& output)
{
  if (output == nullptr) {
    return;
  }
  if constexpr (detail::HasTypedAccept<Outputs::BaseOutput, ResultT>::value) {
    output->accept(results_);
  } else {
    output->acceptAny(getName(), results_);
  }
}

template <typename ModelT, typename ResultT>
const std::vector<cv::Rect> ModelInference<ModelT, ResultT>::getFilteredROIs(const std::string filter_conditions) const
{
  if (!filter_conditions.empty()) {
    slog::err << getName() << " does not support filtering now! "
              << "Filter conditions: " << filter_conditions << slog::endl;
  }
  std::vector<cv::Rect> filtered_rois;
  for (const auto& res : results_) {
    filtered_rois.push_back(res.getLocation());
  }
  return filtered_rois;
}
}  // namespace openvino_wrapper_lib

#endif  // OPENVINO_WRAPPER_LIB__INFERENCES__MODEL_INFERENCE_IMPL_HPP_
