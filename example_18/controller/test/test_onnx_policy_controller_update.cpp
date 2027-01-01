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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/msg/float64_values.hpp"
#include "control_msgs/msg/keys.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "onnx_policy_controller/onnx_policy_controller.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_lifecycle/state.hpp"

using controller_interface::return_type;
using hardware_interface::CommandInterface;
using hardware_interface::LoanedCommandInterface;

namespace
{
const std::vector<std::string> JOINTS = {
  "left_hip_yaw",   "left_hip_roll",   "left_hip_pitch", "left_knee",  "left_ankle",
  "neck_pitch",     "head_pitch",      "head_yaw",       "head_roll",  "right_hip_yaw",
  "right_hip_roll", "right_hip_pitch", "right_knee",     "right_ankle"};
const std::vector<double> HOME = {0.002, 0.053, -0.63,  1.368,  -0.784, 0.0,   0.0,
                                  0.0,   0.0,   -0.003, -0.065, 0.635,  1.379, -0.796};
}  // namespace

// Exercises the real controller update() with the shipped policy, without simulation.
class OnnxPolicyControllerUpdateTest : public ::testing::Test
{
protected:
  static void SetUpTestCase() { rclcpp::init(0, nullptr); }
  static void TearDownTestCase() { rclcpp::shutdown(); }

  return_type init_controller(const std::vector<rclcpp::Parameter> & extra_params)
  {
    controller_ = std::make_unique<onnx_policy_controller::OnnxPolicyController>();
    std::vector<rclcpp::Parameter> parameters = {
      rclcpp::Parameter("joints", JOINTS), rclcpp::Parameter("model_path", ONNX_MODEL_PATH)};
    parameters.insert(parameters.end(), extra_params.begin(), extra_params.end());

    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "onnx_policy_controller";
    params.node_options = controller_->define_custom_node_options();
    params.node_options.parameter_overrides(parameters);
    const auto result = controller_->init(params);
    executor_.add_node(controller_->get_node()->get_node_base_interface());
    return result;
  }

  void SetUpController(const std::vector<rclcpp::Parameter> & extra_params = {})
  {
    ASSERT_EQ(init_controller(extra_params), return_type::OK);

    std::vector<LoanedCommandInterface> command_ifs;
    for (const auto & joint : JOINTS)
    {
      // Command interfaces start as NaN, so any write by the controller is observable.
      command_interfaces_.push_back(std::make_shared<CommandInterface>(joint, "position"));
      command_ifs.emplace_back(command_interfaces_.back(), nullptr);
    }
    controller_->assign_interfaces(std::move(command_ifs), {});

    ASSERT_EQ(
      controller_->get_node()->configure().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(
      controller_->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  void TearDown() override
  {
    if (controller_)
    {
      executor_.remove_node(controller_->get_node()->get_node_base_interface());
    }
    controller_.reset();
    command_interfaces_.clear();
  }

  return_type update()
  {
    return controller_->update(rclcpp::Time(0, 0), rclcpp::Duration::from_seconds(0.02));
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end)
    {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  template <typename Message>
  void publish(const std::string & topic, const Message & message)
  {
    auto test_node = std::make_shared<rclcpp::Node>("test_publisher");
    auto publisher = test_node->create_publisher<Message>(topic, rclcpp::QoS(1).transient_local());
    // Publishing before discovery matched a volatile subscription drops the message
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (publisher->get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_GT(publisher->get_subscription_count(), 0u) << "controller subscription never matched";
    publisher->publish(message);
    spin_for(std::chrono::milliseconds(100));
  }

  std::unique_ptr<onnx_policy_controller::OnnxPolicyController> controller_;
  std::vector<CommandInterface::SharedPtr> command_interfaces_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(OnnxPolicyControllerUpdateTest, NoSensorDataDoesNotRunOrWriteCommands)
{
  SetUpController();

  EXPECT_EQ(update(), return_type::OK);
  for (size_t i = 0; i < command_interfaces_.size(); ++i)
  {
    EXPECT_TRUE(std::isnan(command_interfaces_[i]->get_optional().value()))
      << "joint " << JOINTS[i] << " was written before any sensor data arrived";
  }
}

TEST_F(OnnxPolicyControllerUpdateTest, NoVelocityCommandHoldsDefaultPose)
{
  // No stabilization delay, so a wrongly triggered policy would act on the very first update.
  SetUpController(
    {rclcpp::Parameter("default_joint_positions", HOME),
     rclcpp::Parameter("stabilization_delay", 0)});

  publish("state_interfaces_broadcaster/values", control_msgs::msg::Float64Values());

  // Without a velocity command the policy must not run; the controller holds the standing pose.
  ASSERT_EQ(update(), return_type::OK);
  for (size_t i = 0; i < command_interfaces_.size(); ++i)
  {
    EXPECT_DOUBLE_EQ(command_interfaces_[i]->get_optional().value(), HOME[i]) << JOINTS[i];
  }
}

TEST_F(OnnxPolicyControllerUpdateTest, EachBackendGivesTheRecordedCommands)
{
  // The last of 280 updates, recorded from the bundled ONNX model. The stabilization delay and the
  // blend-in are over then, and the left knee is at its position limit.
  const std::vector<double> recorded = {0.0324,  0.0767, -0.7853, 1.3880, -0.7738,
                                        0.0663,  0.0094, -0.1189, 0.1435, -0.0742,
                                        -0.1029, 0.5993, 1.4298,  -0.6503};
  std::vector<double> limits_max(JOINTS.size(), 3.0);
  limits_max[3] = recorded[3];

  // IMU, joint positions and joint velocities of the standing robot. Only their order matters.
  control_msgs::msg::Float64Values sensors;
  sensors.values.resize(10 + 2 * JOINTS.size());
  sensors.values[9] = 9.8;
  std::copy(HOME.begin(), HOME.end(), sensors.values.begin() + 10);
  control_msgs::msg::Keys names;
  names.keys.resize(sensors.values.size());
  ros2_control_demo_example_18::msg::VelocityCommandWithHead walk_forward;
  walk_forward.base_velocity.linear.x = 0.15;

  std::vector<std::pair<std::string, std::string>> backends = {{"onnxruntime", ONNX_MODEL_PATH}};
#ifdef EXAMPLE_18_WITH_EXECUTORCH
  backends.emplace_back("executorch", PTE_MODEL_PATH);
#endif
  for (const auto & [inference_backend, model_path] : backends)
  {
    SetUpController(
      {rclcpp::Parameter("inference_backend", inference_backend),
       rclcpp::Parameter("model_path", model_path),
       rclcpp::Parameter("default_joint_positions", HOME),
       rclcpp::Parameter("joint_position_limits_min", std::vector<double>(JOINTS.size(), -3.0)),
       rclcpp::Parameter("joint_position_limits_max", limits_max)});
    publish("state_interfaces_broadcaster/names", names);
    publish("state_interfaces_broadcaster/values", sensors);
    publish("onnx_policy_controller/cmd_velocity_with_head", walk_forward);
    for (int step = 0; step < 280; ++step)
    {
      ASSERT_EQ(update(), return_type::OK);
    }
    for (size_t i = 0; i < JOINTS.size(); ++i)
    {
      EXPECT_NEAR(command_interfaces_[i]->get_optional().value(), recorded[i], 1e-3)
        << JOINTS[i] << " with " << inference_backend;
    }
    TearDown();
  }
}

// Only ONNX Runtime can load this model, so configuring would work if the parameter were ignored.
TEST_F(OnnxPolicyControllerUpdateTest, BackendParameterSelectsTheBackend)
{
  ASSERT_EQ(
    init_controller({rclcpp::Parameter("inference_backend", "executorch")}), return_type::OK);
  EXPECT_EQ(
    controller_->get_node()->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(OnnxPolicyControllerUpdateTest, UnknownBackendIsRejected)
{
  EXPECT_EQ(
    init_controller({rclcpp::Parameter("inference_backend", "not_a_backend")}), return_type::ERROR);
}

TEST(OnnxPolicyControllerCommandMapping, VelocityCommandToPolicyInput)
{
  ros2_control_demo_example_18::msg::VelocityCommandWithHead msg;
  msg.base_velocity.linear.x = 0.1;
  msg.base_velocity.linear.y = 0.2;
  msg.base_velocity.angular.z = 0.3;
  msg.neck_pitch = 0.4;
  msg.head_pitch = 0.5;
  msg.head_yaw = 0.6;
  msg.head_roll = 0.7;

  EXPECT_EQ(
    onnx_policy_controller::OnnxPolicyController::velocity_command_to_policy_input(msg),
    std::vector<double>({0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7}));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
