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

#ifndef ONNX_POLICY_CONTROLLER__POLICY_HPP_
#define ONNX_POLICY_CONTROLLER__POLICY_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace onnx_policy_controller
{

/**
 * @brief A policy model with one float input and one float output.
 *
 * OnnxPolicyController picks the implementation with its inference_backend parameter.
 */
class Policy
{
public:
  virtual ~Policy() = default;

  /**
   * @brief Load the model at @p model_path.
   * @throws std::exception if the model cannot be loaded or does not have exactly one input and
   * one output.
   */
  virtual void load(const std::string & model_path) = 0;

  /// Shape of the model input. -1 marks a dynamic dimension of an ONNX model.
  virtual const std::vector<int64_t> & input_shape() const = 0;

  /// Shape of the model output. -1 marks a dynamic dimension of an ONNX model.
  virtual const std::vector<int64_t> & output_shape() const = 0;

  /**
   * @brief Run the model on @p inputs and store its output in @p outputs.
   * @throws std::exception if the model fails.
   */
  virtual void run(const std::vector<float> & inputs, std::vector<double> & outputs) = 0;
};

}  // namespace onnx_policy_controller

#endif  // ONNX_POLICY_CONTROLLER__POLICY_HPP_
