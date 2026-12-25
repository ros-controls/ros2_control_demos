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
// Authors: Julia Jia

#ifndef ONNX_POLICY_CONTROLLER__ONNX_POLICY_HPP_
#define ONNX_POLICY_CONTROLLER__ONNX_POLICY_HPP_

#include <onnxruntime_cxx_api.h>

#include <string>
#include <vector>

#include "onnx_policy_controller/policy.hpp"

namespace onnx_policy_controller
{

/**
 * @brief Runs an ONNX model with ONNX Runtime, on one thread.
 */
class OnnxPolicy : public Policy
{
public:
  explicit OnnxPolicy(const std::string & model_path);

  const std::vector<int64_t> & input_shape() const override { return input_shape_; }

  const std::vector<int64_t> & output_shape() const override { return output_shape_; }

  void run(const std::vector<float> & inputs, std::vector<double> & outputs) override;

  /**
   * @brief Resolve dynamic (-1) dimensions of an ONNX input shape for a flat input buffer.
   *
   * Leading dynamic dimensions (e.g. a batch dimension) are set to 1 and the last dynamic
   * dimension takes the remaining elements, so that the product of the returned shape equals
   * @p input_size. An empty shape resolves to {input_size}.
   *
   * @param model_shape Input shape reported by the ONNX model.
   * @param input_size Number of elements in the input buffer.
   * @return Fully static shape whose element count equals @p input_size.
   * @throws std::invalid_argument if @p input_size is not compatible with the static dimensions.
   */
  static std::vector<int64_t> resolve_input_shape(
    const std::vector<int64_t> & model_shape, size_t input_size);

private:
  // Declared before the session, so that the session is destroyed first.
  Ort::Env onnx_env_;
  Ort::MemoryInfo onnx_memory_info_;
  Ort::Session onnx_session_;
  std::string input_name_;
  std::string output_name_;
  std::vector<int64_t> input_shape_;
  std::vector<int64_t> output_shape_;
};

}  // namespace onnx_policy_controller

#endif  // ONNX_POLICY_CONTROLLER__ONNX_POLICY_HPP_
