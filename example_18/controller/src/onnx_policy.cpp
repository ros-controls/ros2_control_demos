// Copyright (C) 2026 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Authors: Julia Jia

#include "onnx_policy_controller/onnx_policy.hpp"

#include <stdexcept>

namespace onnx_policy_controller
{

void OnnxPolicy::load(const std::string & model_path)
{
  onnx_env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "LocomotionController");
  onnx_memory_info_ = std::make_unique<Ort::MemoryInfo>(
    Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault));
  Ort::SessionOptions session_options;
  session_options.SetIntraOpNumThreads(1);
  session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_BASIC);
  onnx_session_ = std::make_unique<Ort::Session>(*onnx_env_, model_path.c_str(), session_options);
  Ort::AllocatorWithDefaultOptions allocator;
  size_t num_inputs = onnx_session_->GetInputCount();
  size_t num_outputs = onnx_session_->GetOutputCount();
  if (num_inputs != 1)
  {
    throw std::runtime_error("Model has " + std::to_string(num_inputs) + " inputs, expected 1");
  }
  if (num_outputs != 1)
  {
    throw std::runtime_error("Model has " + std::to_string(num_outputs) + " outputs, expected 1");
  }

  input_names_.clear();
  auto input_name = onnx_session_->GetInputNameAllocated(0, allocator);
  input_names_.push_back(std::string(input_name.get()));
  input_shape_ = onnx_session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();

  output_names_.clear();
  auto output_name = onnx_session_->GetOutputNameAllocated(0, allocator);
  output_names_.push_back(std::string(output_name.get()));
  output_shape_ = onnx_session_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();

  input_name_ptrs_ = {input_names_.front().c_str()};
  output_name_ptrs_ = {output_names_.front().c_str()};
}

void OnnxPolicy::run(const std::vector<float> & inputs, std::vector<double> & outputs)
{
  const size_t input_size = inputs.size();
  const std::vector<int64_t> input_shape = resolve_input_shape(input_shape_, input_size);
  Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
    *onnx_memory_info_, const_cast<float *>(inputs.data()), input_size, input_shape.data(),
    input_shape.size());
  auto output_tensors = onnx_session_->Run(
    Ort::RunOptions{nullptr}, input_name_ptrs_.data(), &input_tensor, 1, output_name_ptrs_.data(),
    1);
  const float * float_array = output_tensors.front().GetTensorMutableData<float>();
  const size_t output_size = output_tensors.front().GetTensorTypeAndShapeInfo().GetElementCount();
  outputs.assign(float_array, float_array + output_size);
}

std::vector<int64_t> OnnxPolicy::resolve_input_shape(
  const std::vector<int64_t> & model_shape, size_t input_size)
{
  if (model_shape.empty())
  {
    return {static_cast<int64_t>(input_size)};
  }

  std::vector<int64_t> resolved = model_shape;
  int64_t static_elements = 1;
  int last_dynamic = -1;
  for (size_t i = 0; i < resolved.size(); ++i)
  {
    if (resolved[i] == -1)
    {
      // Leading dynamic dims (typically the batch dim) are 1; the last one gets the remainder.
      resolved[i] = 1;
      last_dynamic = static_cast<int>(i);
    }
    else
    {
      static_elements *= resolved[i];
    }
  }

  const auto total = static_cast<int64_t>(input_size);
  if (static_elements <= 0 || total % static_elements != 0)
  {
    throw std::invalid_argument(
      "Input size " + std::to_string(input_size) + " is incompatible with model input shape " +
      format_shape_string(model_shape));
  }
  if (last_dynamic >= 0)
  {
    resolved[static_cast<size_t>(last_dynamic)] = total / static_elements;
  }
  else if (static_elements != total)
  {
    throw std::invalid_argument(
      "Input size " + std::to_string(input_size) + " does not match model input shape " +
      format_shape_string(model_shape));
  }
  return resolved;
}

std::string OnnxPolicy::format_shape_string(const std::vector<int64_t> & shape)
{
  std::string shape_str = "[";
  for (size_t i = 0; i < shape.size(); ++i)
  {
    if (i > 0) shape_str += ", ";
    if (shape[i] == -1)
    {
      shape_str += "dynamic";
    }
    else
    {
      shape_str += std::to_string(shape[i]);
    }
  }
  shape_str += "]";
  return shape_str;
}

}  // namespace onnx_policy_controller
