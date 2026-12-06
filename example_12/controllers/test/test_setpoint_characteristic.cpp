// Copyright (c) 2026, ros2_control development team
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

#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "setpoint_characteristic_controller/setpoint_characteristic_controller.hpp"

using setpoint_characteristic_controller::interpolate;
using setpoint_characteristic_controller::validate_characteristic;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInfinity = std::numeric_limits<double>::infinity();

TEST(SetpointCharacteristic, interpolate_clamps_and_interpolates)
{
  const std::vector<double> input{-1.0, -0.2, 0.2, 1.0};
  const std::vector<double> output{-0.9, 0.0, 0.0, 1.1};
  EXPECT_DOUBLE_EQ(interpolate(-5.0, input, output), -0.9);
  EXPECT_DOUBLE_EQ(interpolate(0.1, input, output), 0.0);
  EXPECT_DOUBLE_EQ(interpolate(0.6, input, output), 0.55);
  EXPECT_DOUBLE_EQ(interpolate(5.0, input, output), 1.1);
}

TEST(SetpointCharacteristic, valid_characteristic)
{
  EXPECT_EQ(validate_characteristic({-1.0, 0.0, 1.0}, {-2.0, 0.0, 2.0}), "");
}

TEST(SetpointCharacteristic, rejects_invalid_sizes_and_not_increasing_input)
{
  // interpolate() needs at least two breakpoints
  EXPECT_NE(validate_characteristic({}, {}), "");
  EXPECT_NE(validate_characteristic({1.0}, {2.0}), "");
  EXPECT_NE(validate_characteristic({-1.0, 0.0, 1.0}, {-2.0, 2.0}), "");
  EXPECT_NE(validate_characteristic({-1.0, 0.0, 0.0}, {-2.0, 0.0, 2.0}), "");
}

TEST(SetpointCharacteristic, rejects_non_finite_values)
{
  // NaN compares false, so it would pass the increasing check and make interpolate() read
  // past the breakpoints
  EXPECT_NE(validate_characteristic({-1.0, 0.0, kNaN}, {-2.0, 0.0, 2.0}), "");
  EXPECT_NE(validate_characteristic({-1.0, 0.0, kInfinity}, {-2.0, 0.0, 2.0}), "");
  EXPECT_NE(validate_characteristic({-1.0, 0.0, 1.0}, {-2.0, kNaN, 2.0}), "");
  EXPECT_NE(validate_characteristic({-1.0, 0.0, 1.0}, {-kInfinity, 0.0, 2.0}), "");
}
