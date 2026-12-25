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

namespace
{
std::vector<int64_t> float_tensor_shape(const Ort::TypeInfo & type_info, const std::string & what)
{
  if (
    type_info.GetONNXType() != ONNX_TYPE_TENSOR ||
    type_info.GetTensorTypeAndShapeInfo().GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
  {
    throw std::runtime_error(what + " is not a float tensor");
  }
  return type_info.GetTensorTypeAndShapeInfo().GetShape();
}
}  // namespace

OnnxPolicy::OnnxPolicy(const std::string & model_path)
: onnx_env_(ORT_LOGGING_LEVEL_WARNING, "LocomotionController"),
  onnx_memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),
  onnx_session_(nullptr)
{
  Ort::SessionOptions session_options;
  session_options.SetIntraOpNumThreads(1);
  session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_BASIC);
  onnx_session_ = Ort::Session(onnx_env_, model_path.c_str(), session_options);
  if (onnx_session_.GetInputCount() != 1 || onnx_session_.GetOutputCount() != 1)
  {
    throw std::runtime_error("Model must have one input and one output");
  }

  Ort::AllocatorWithDefaultOptions allocator;
  input_name_ = onnx_session_.GetInputNameAllocated(0, allocator).get();
  output_name_ = onnx_session_.GetOutputNameAllocated(0, allocator).get();
  input_shape_ = float_tensor_shape(onnx_session_.GetInputTypeInfo(0), "Input");
  output_shape_ = float_tensor_shape(onnx_session_.GetOutputTypeInfo(0), "Output");
}

void OnnxPolicy::run(const std::vector<float> & inputs, std::vector<double> & outputs)
{
  const size_t input_size = inputs.size();
  const std::vector<int64_t> input_shape = resolve_input_shape(input_shape_, input_size);
  Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
    onnx_memory_info_, const_cast<float *>(inputs.data()), input_size, input_shape.data(),
    input_shape.size());
  const char * input_name = input_name_.c_str();
  const char * output_name = output_name_.c_str();
  auto output_tensors =
    onnx_session_.Run(Ort::RunOptions{nullptr}, &input_name, &input_tensor, 1, &output_name, 1);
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

}  // namespace onnx_policy_controller
