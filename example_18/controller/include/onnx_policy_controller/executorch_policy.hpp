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

#ifndef ONNX_POLICY_CONTROLLER__EXECUTORCH_POLICY_HPP_
#define ONNX_POLICY_CONTROLLER__EXECUTORCH_POLICY_HPP_

#include <string>
#include <vector>

#include "executorch/extension/module/module.h"
#include "executorch/extension/tensor/tensor_ptr.h"
#include "onnx_policy_controller/policy.hpp"

namespace onnx_policy_controller
{

/**
 * @brief Runs a policy exported to an ExecuTorch program (.pte) with XNNPACK, on the calling
 * thread.
 */
class ExecuTorchPolicy : public Policy
{
public:
  explicit ExecuTorchPolicy(const std::string & model_path);

  const std::vector<int64_t> & input_shape() const override { return input_shape_; }

  const std::vector<int64_t> & output_shape() const override { return output_shape_; }

  void run(const std::vector<float> & inputs, std::vector<double> & outputs) override;

private:
  executorch::extension::Module module_;
  executorch::extension::TensorPtr input_;
  std::vector<int64_t> input_shape_;
  std::vector<int64_t> output_shape_;
};

}  // namespace onnx_policy_controller

#endif  // ONNX_POLICY_CONTROLLER__EXECUTORCH_POLICY_HPP_
