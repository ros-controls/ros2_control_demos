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

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "onnx_policy_controller/onnx_policy.hpp"

using onnx_policy_controller::OnnxPolicy;

class TestOnnxShapeHandling : public ::testing::Test
{
protected:
  void SetUp() override {}
};

// Test format_shape_string with various shapes
TEST_F(TestOnnxShapeHandling, FormatShapeString)
{
  const auto format_shape_string = &onnx_policy_controller::format_shape_string;
  EXPECT_EQ(format_shape_string({1, 46}), "[1, 46]");
  EXPECT_EQ(format_shape_string({-1, 46}), "[dynamic, 46]");
  EXPECT_EQ(format_shape_string({46}), "[46]");
  EXPECT_EQ(format_shape_string({-1, -1}), "[dynamic, dynamic]");
  EXPECT_EQ(format_shape_string({}), "[]");
}

// Test resolve_dynamic_shape with various model shapes
TEST_F(TestOnnxShapeHandling, ResolveDynamicShape)
{
  const auto resolve_dynamic_shape = &OnnxPolicy::resolve_input_shape;
  size_t actual_size = 46;

  // Static shape (no changes)
  auto result = resolve_dynamic_shape({46}, actual_size);
  EXPECT_EQ(result, std::vector<int64_t>({46}));

  // Dynamic dimension
  result = resolve_dynamic_shape({-1}, actual_size);
  EXPECT_EQ(result, std::vector<int64_t>({46}));

  // Multiple dimensions with dynamic
  result = resolve_dynamic_shape({1, -1}, actual_size);
  EXPECT_EQ(result, std::vector<int64_t>({1, 46}));

  // Dynamic batch dimension must resolve to 1, not to the full input size
  result = resolve_dynamic_shape({-1, 46}, actual_size);
  EXPECT_EQ(result, std::vector<int64_t>({1, 46}));

  // Several dynamic dimensions: leading ones become 1, the last one takes the remainder
  result = resolve_dynamic_shape({-1, -1}, actual_size);
  EXPECT_EQ(result, std::vector<int64_t>({1, 46}));

  // Input size not divisible by the static dimensions cannot be reshaped
  EXPECT_THROW(resolve_dynamic_shape({-1, 45}, actual_size), std::invalid_argument);
}

// Test shape size calculation and dynamic dimension detection
TEST_F(TestOnnxShapeHandling, CalculateModelInputSize)
{
  auto calculate_size = [](const std::vector<int64_t> & shape)
  {
    size_t model_input_size = 1;
    bool has_dynamic_dim = false;
    for (auto dim : shape)
    {
      if (dim == -1)
      {
        has_dynamic_dim = true;
      }
      else if (dim > 0)
      {
        model_input_size *= static_cast<size_t>(dim);
      }
    }
    return std::make_pair(model_input_size, has_dynamic_dim);
  };

  auto [size1, dynamic1] = calculate_size({1, 46});
  EXPECT_FALSE(dynamic1);
  EXPECT_EQ(size1, 46u);

  auto [size2, dynamic2] = calculate_size({-1, 46});
  EXPECT_TRUE(dynamic2);
  EXPECT_EQ(size2, 46u);

  auto [size3, dynamic3] = calculate_size({46});
  EXPECT_FALSE(dynamic3);
  EXPECT_EQ(size3, 46u);
}

// Test dimension matching validation
TEST_F(TestOnnxShapeHandling, DimensionMatching)
{
  size_t expected_input_size = 46;  // 10 + 3*12 joints

  // Match case
  size_t model_input_size = 46;
  bool has_dynamic_dim = false;
  bool matches = (!has_dynamic_dim && model_input_size == expected_input_size);
  EXPECT_TRUE(matches);

  // Mismatch case
  model_input_size = 48;
  has_dynamic_dim = false;
  matches = (!has_dynamic_dim && model_input_size == expected_input_size);
  EXPECT_FALSE(matches);

  // Dynamic dimension skips validation
  has_dynamic_dim = true;
  bool should_validate = !has_dynamic_dim;
  EXPECT_FALSE(should_validate);
}

// run() reads the output as floats, so a model that returns another type must not load.
TEST(OnnxPolicyTest, NonFloatOutputThrows)
{
  // An ONNX model with one Cast node, which turns a float into a double.
  const std::string model =
    "\x08\x08:2\n\x17\n\x01x\x12\x01y\"\x04"
    "Cast*\t\n\x02to\x18\x0b\xa0\x01\x02\x12\x01gZ\t\n\x01x\x12\x04\n\x02\x08\x01"
    "b\t\n\x01y\x12\x04\n\x02\x08\x0b"
    "B\x02\x10\r";
  const std::string path = ::testing::TempDir() + "float_to_double.onnx";
  std::ofstream(path, std::ios::binary) << model;
  EXPECT_THROW(OnnxPolicy{path}, std::runtime_error);
  std::filesystem::remove(path);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
