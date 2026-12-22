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

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "onnx_policy_controller/executorch_policy.hpp"
#include "onnx_policy_controller/onnx_policy.hpp"

using onnx_policy_controller::ExecuTorchPolicy;
using onnx_policy_controller::OnnxPolicy;

namespace
{
constexpr size_t kObservationSize = 101;
constexpr size_t kActionSize = 14;

void expect_changed_byte_throws(size_t offset, char value)
{
  std::ifstream bundled(PTE_MODEL_PATH, std::ios::binary);
  std::string program(std::istreambuf_iterator<char>(bundled), {});
  program.at(offset) = value;
  const std::string path = ::testing::TempDir() + "changed_policy.pte";
  std::ofstream(path, std::ios::binary) << program;
  EXPECT_THROW(ExecuTorchPolicy{path}, std::runtime_error);
  std::filesystem::remove(path);
}
}  // namespace

// First in this file, so no earlier test has started a thread pool that would hide a new one.
TEST(ExecuTorchPolicyTest, LoadStartsNoThreads)
{
#if !defined(__linux__)
  GTEST_SKIP() << "Thread counting reads /proc";
#else
  const auto thread_count = []
  {
    const std::filesystem::directory_iterator tasks("/proc/self/task");
    return std::distance(begin(tasks), end(tasks));
  };
  const auto threads_before = thread_count();
  ExecuTorchPolicy policy(PTE_MODEL_PATH);
  std::vector<double> actions;
  policy.run(std::vector<float>(kObservationSize), actions);
  EXPECT_EQ(thread_count(), threads_before);
#endif
}

TEST(ExecuTorchPolicyTest, LoadsBundledPolicy)
{
  const ExecuTorchPolicy policy(PTE_MODEL_PATH);
  EXPECT_EQ(policy.input_shape(), std::vector<int64_t>({1, kObservationSize}));
  EXPECT_EQ(policy.output_shape(), std::vector<int64_t>({1, kActionSize}));
}

TEST(ExecuTorchPolicyTest, MissingFileThrows)
{
  EXPECT_THROW(ExecuTorchPolicy{"does_not_exist.pte"}, std::runtime_error);
}

TEST(ExecuTorchPolicyTest, DamagedFileThrows)
{
  // Part of the offset of the execution plan, which now points far outside of the file.
  expect_changed_byte_throws(87, 0x7f);
}

TEST(ExecuTorchPolicyTest, OutputWithoutPlannedMemoryThrows)
{
  // The output then has no memory plan, as after an export with alloc_graph_output=False.
  expect_changed_byte_throws(1454, 0);
}

TEST(ExecuTorchPolicyTest, WrongInputSizeThrows)
{
  ExecuTorchPolicy policy(PTE_MODEL_PATH);
  std::vector<double> actions;
  EXPECT_THROW(
    policy.run(std::vector<float>(kObservationSize - 1), actions), std::invalid_argument);
}

// The bundled program carries the weights of example_18's ONNX policy, so both must agree.
TEST(ExecuTorchPolicyTest, MatchesOnnxRuntimeOnSameWeights)
{
  ExecuTorchPolicy executorch(PTE_MODEL_PATH);
  OnnxPolicy onnx(ONNX_MODEL_PATH);
  std::mt19937 generator(42);
  std::normal_distribution<float> distribution;
  std::vector<float> observation(kObservationSize);
  std::vector<double> actions, expected;
  for (int sample = 0; sample < 100; ++sample)
  {
    std::generate(observation.begin(), observation.end(), [&] { return distribution(generator); });
    executorch.run(observation, actions);
    onnx.run(observation, expected);
    ASSERT_EQ(actions.size(), kActionSize);
    ASSERT_EQ(expected.size(), kActionSize);
    for (size_t i = 0; i < kActionSize; ++i)
    {
      EXPECT_NEAR(actions[i], expected[i], 1e-5) << "action " << i;
    }
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
