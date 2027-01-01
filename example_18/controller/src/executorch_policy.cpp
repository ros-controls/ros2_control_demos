// Copyright (C) 2026 ros2_control Development Team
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
//
// Authors: Anthony Shoumikhin

#include "onnx_policy_controller/executorch_policy.hpp"

#include <algorithm>
#include <stdexcept>

#include "executorch/extension/tensor/tensor_ptr_maker.h"
#include "executorch/extension/threadpool/threadpool_guard.h"

namespace onnx_policy_controller
{

using executorch::extension::zeros;
using executorch::extension::threadpool::NoThreadPoolGuard;
using executorch::runtime::Error;
using executorch::runtime::Program;
using executorch::runtime::Result;
using executorch::runtime::TensorInfo;

namespace
{
void check(Error error, const std::string & what)
{
  if (error != Error::Ok)
  {
    throw std::runtime_error(what + ": " + to_string(error));
  }
}

std::vector<int64_t> float_tensor_shape(const Result<TensorInfo> & info, const std::string & what)
{
  check(info.error(), what);
  if (info->scalar_type() != executorch::aten::ScalarType::Float)
  {
    throw std::runtime_error(what + " is not a float tensor");
  }
  return {info->sizes().begin(), info->sizes().end()};
}
}  // namespace

ExecuTorchPolicy::ExecuTorchPolicy(const std::string & model_path) : module_(model_path)
{
  // The default verification reads only the file header, so a damaged program could crash here.
  check(module_.load(Program::Verification::InternalConsistency), "Cannot load program");
  const auto forward = module_.method_meta("forward");
  check(forward.error(), "Program has no forward method");
  if (forward->num_inputs() != 1 || forward->num_outputs() != 1)
  {
    throw std::runtime_error("Policy must have one input and one output");
  }
  input_shape_ = float_tensor_shape(forward->input_tensor_meta(0), "Input");
  output_shape_ = float_tensor_shape(forward->output_tensor_meta(0), "Output");
  if (!forward->output_tensor_meta(0)->is_memory_planned())
  {
    throw std::runtime_error("Output has no memory planned at export time");
  }
  input_ = zeros({input_shape_.begin(), input_shape_.end()});

  // XNNPACK takes ExecuTorch's thread pool when the method is loaded. Without it the policy
  // runs on the calling thread, which keeps the control loop free of extra worker threads.
  NoThreadPoolGuard single_threaded;
  check(module_.load_forward(), "Cannot load forward method");
}

void ExecuTorchPolicy::run(const std::vector<float> & inputs, std::vector<double> & outputs)
{
  if (inputs.size() != static_cast<size_t>(input_->numel()))
  {
    throw std::invalid_argument(
      "Policy expects " + std::to_string(input_->numel()) + " inputs, got " +
      std::to_string(inputs.size()));
  }
  std::copy(inputs.begin(), inputs.end(), input_->mutable_data_ptr<float>());
  const auto result = module_.forward(input_);
  check(result.error(), "Policy failed");
  const auto & actions = result->front().toTensor();
  const float * data = actions.const_data_ptr<float>();
  outputs.assign(data, data + actions.numel());
}

}  // namespace onnx_policy_controller
