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

#include <algorithm>
#include <regex>
#include <stdexcept>

#include "ament_index_cpp/version.h"
#if AMENT_INDEX_CPP_VERSION_MINOR >= 13
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif
#include "controller_interface/controller_interface.hpp"

#include "onnx_policy_controller/onnx_policy.hpp"
#include "onnx_policy_controller/onnx_policy_controller.hpp"
#ifdef EXAMPLE_18_WITH_EXECUTORCH
#include "onnx_policy_controller/executorch_policy.hpp"
#endif

namespace onnx_policy_controller
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

// Constants for throttled logging (steps)
namespace
{
constexpr int LOG_INTERVAL_CONTROL = 50;     // ~1 second at 50Hz
constexpr int LOG_INTERVAL_CLIP = 25;        // Every 25 updates
constexpr int LOG_INTERVAL_CMD_WRITE = 250;  // Less frequent

std::unique_ptr<Policy> make_policy(
  const std::string & inference_backend, const std::string & model_path)
{
  if (inference_backend == "executorch")
  {
#ifdef EXAMPLE_18_WITH_EXECUTORCH
    return std::make_unique<ExecuTorchPolicy>(model_path);
#else
    throw std::runtime_error(
      "example_18 was built without ExecuTorch. Install executorch_vendor, then build "
      "example_18 again with --cmake-clean-cache.");
#endif
  }
  return std::make_unique<OnnxPolicy>(model_path);
}
}  // anonymous namespace

CallbackReturn OnnxPolicyController::on_init()
{
  try
  {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Init failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  model_loaded_ = false;
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration OnnxPolicyController::command_interface_configuration() const
{
  InterfaceConfiguration command_interfaces_config;
  command_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  command_interfaces_config.names = command_interface_names_;

  return command_interfaces_config;
}

InterfaceConfiguration OnnxPolicyController::state_interface_configuration() const
{
  // This controller doesn't need state interfaces - it subscribes to topics
  return InterfaceConfiguration{controller_interface::interface_configuration_type::NONE};
}

CallbackReturn OnnxPolicyController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = param_listener_->get_params();

  joint_names_ = params_.joints;

  // Get model path and expand $(find-pkg-share ...) substitution
  std::string raw_model_path = params_.model_path;
  std::regex pkg_share_regex(R"(\$\(find-pkg-share\s+([^\)]+)\))");
  std::smatch match;
  if (std::regex_search(raw_model_path, match, pkg_share_regex))
  {
    std::string package_name = match[1].str();
#if AMENT_INDEX_CPP_VERSION_MINOR >= 13
    std::string package_share = ament_index_cpp::get_package_share_path(package_name).string();
#else
    std::string package_share = ament_index_cpp::get_package_share_directory(package_name);
#endif
    model_path_ = std::regex_replace(raw_model_path, pkg_share_regex, package_share);
  }
  else
  {
    model_path_ = raw_model_path;
  }
  interfaces_broadcaster_topic_ = params_.interfaces_broadcaster_topic;
  interfaces_broadcaster_names_topic_ = params_.interfaces_broadcaster_names_topic;
  velocity_command_topic_ = params_.velocity_command_topic;
  left_contact_sensor_name_ = params_.left_contact_sensor_name;
  right_contact_sensor_name_ = params_.right_contact_sensor_name;

  if (joint_names_.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "No joints specified");
    return CallbackReturn::ERROR;
  }

  if (model_path_.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Model path not specified");
    return CallbackReturn::ERROR;
  }

  model_input_size_ = static_cast<int>(params_.model_input_size);
  model_output_size_ = static_cast<int>(params_.model_output_size);

  command_interface_names_.clear();
  for (const auto & joint_name : joint_names_)
  {
    command_interface_names_.push_back(joint_name + "/position");
  }

  // TODO(juliaj): Check whether this is valid.
  previous_action_.resize(joint_names_.size(), 0.0);

  update_count_ = 0;

  bool imu_upside_down = params_.imu_upside_down;
  phase_frequency_factor_offset_ = params_.phase_frequency_factor_offset;
  num_steps_in_gait_period_ = params_.num_steps_in_gait_period;

  observation_formatter_ = std::make_unique<ObservationFormatter>(joint_names_);
  observation_formatter_->set_num_steps_in_gait_period(num_steps_in_gait_period_);
  observation_formatter_->set_imu_upside_down(imu_upside_down);
  observation_formatter_->set_gyro_deadband(params_.gyro_deadband);

  RCLCPP_DEBUG(get_node()->get_logger(), "IMU: upside_down=%s", imu_upside_down ? "true" : "false");

  action_processor_ = std::make_unique<ActionProcessor>(joint_names_, params_.action_scale, true);
  std::vector<double> param_default_positions = params_.default_joint_positions;

  default_joint_positions_.resize(joint_names_.size(), 0.0);
  if (param_default_positions.size() == joint_names_.size())
  {
    default_joint_positions_ = param_default_positions;
    observation_formatter_->set_default_joint_positions(default_joint_positions_);
    default_joint_positions_initialized_ = true;

    RCLCPP_DEBUG(
      get_node()->get_logger(), "Default positions from config (%zu joints)",
      default_joint_positions_.size());
  }
  else
  {
    default_joint_positions_initialized_ = false;
    RCLCPP_WARN(
      get_node()->get_logger(),
      "default_joint_positions parameter size (%zu) != joint count (%zu). Will read from sensors "
      "on first update.",
      param_default_positions.size(), joint_names_.size());
  }

  max_motor_velocity_ = params_.max_motor_velocity;
  joint_position_limits_min_ = params_.joint_position_limits_min;
  joint_position_limits_max_ = params_.joint_position_limits_max;
  joint_position_limits_enabled_ = joint_position_limits_min_.size() == joint_names_.size() &&
                                   joint_position_limits_max_.size() == joint_names_.size();
  if (
    !joint_position_limits_enabled_ &&
    (!joint_position_limits_min_.empty() || !joint_position_limits_max_.empty()))
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "joint_position_limits_min/max size mismatch (min=%zu, max=%zu, joints=%zu). "
      "Position limiting disabled.",
      joint_position_limits_min_.size(), joint_position_limits_max_.size(), joint_names_.size());
  }
  else if (joint_position_limits_enabled_)
  {
    RCLCPP_INFO(
      get_node()->get_logger(), "Joint position limiting enabled for %zu joints",
      joint_names_.size());
  }
  training_control_period_ = params_.training_control_period;
  if (training_control_period_ <= 0.0)
  {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Invalid training_control_period (%.6f). Must be positive. Using default 0.02s.",
      training_control_period_);
    training_control_period_ = 0.02;
  }

  gyro_deadband_ = params_.gyro_deadband;
  stabilization_delay_ = static_cast<int>(params_.stabilization_delay);
  blend_in_steps_ = static_cast<int>(params_.blend_in_steps);
  stabilization_steps_ = 0;
  onnx_active_steps_ = 0;

  // Ref: mujoco_infer.py lines 124-125
  motor_targets_.resize(joint_names_.size(), 0.0);
  prev_motor_targets_.resize(joint_names_.size(), 0.0);
  if (default_joint_positions_initialized_)
  {
    initialize_motor_targets_from_defaults();
  }
  else
  {
    prev_motor_targets_initialized_ = false;
  }

  interface_data_received_ = false;
  velocity_command_received_ = false;
  velocity_cmd_ = ros2_control_demo_example_18::msg::VelocityCommandWithHead();

  // Load model
  if (!load_model(model_path_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to load model from: %s", model_path_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }

  // Create subscribers
  interface_data_subscriber_ = get_node()->create_subscription<control_msgs::msg::Float64Values>(
    interfaces_broadcaster_topic_, rclcpp::SystemDefaultsQoS(),
    [this](const control_msgs::msg::Float64Values::ConstSharedPtr msg)
    {
      rt_interface_data_.set(*msg);
      interface_data_received_ = true;
    });

  interfaces_names_subscriber_ = get_node()->create_subscription<control_msgs::msg::Keys>(
    interfaces_broadcaster_names_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
    [this](const control_msgs::msg::Keys::ConstSharedPtr msg)
    { rt_interface_names_.set(msg->keys); });

  velocity_command_subscriber_ =
    get_node()->create_subscription<ros2_control_demo_example_18::msg::VelocityCommandWithHead>(
      velocity_command_topic_, rclcpp::SystemDefaultsQoS(),
      [this](const ros2_control_demo_example_18::msg::VelocityCommandWithHead::ConstSharedPtr msg)
      {
        rt_velocity_command_.set(*msg);
        velocity_command_received_ = true;
      });

  RCLCPP_DEBUG(get_node()->get_logger(), "Configure complete");
  return CallbackReturn::SUCCESS;
}

CallbackReturn OnnxPolicyController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!model_loaded_)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Model not loaded");
    return CallbackReturn::ERROR;
  }

  // Validate command interfaces
  if (command_interfaces_.size() != command_interface_names_.size())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Expected %zu command interfaces, got %zu",
      command_interface_names_.size(), command_interfaces_.size());
    return CallbackReturn::ERROR;
  }

  RCLCPP_DEBUG(get_node()->get_logger(), "Activate complete");
  return CallbackReturn::SUCCESS;
}

CallbackReturn OnnxPolicyController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return CallbackReturn::SUCCESS;
}

return_type OnnxPolicyController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!interface_data_received_)
  {
    return return_type::OK;
  }
  auto interface_data_op = rt_interface_data_.try_get();
  if (!interface_data_op.has_value())
  {
    return return_type::OK;
  }
  control_msgs::msg::Float64Values interface_data = interface_data_op.value();

  const bool command_received = velocity_command_received_;
  if (command_received)
  {
    // On lock contention keep the last command instead of falling back to zero velocity.
    if (auto velocity_cmd_op = rt_velocity_command_.try_get(); velocity_cmd_op.has_value())
    {
      velocity_cmd_ = velocity_cmd_op.value();
    }
  }
  else if (update_count_ % (LOG_INTERVAL_CMD_WRITE) == 0)  // Log missing command less frequently
  {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 10000,
      "No velocity command received on topic '%s'. Robot will hold default pose.",
      velocity_command_topic_.c_str());
  }
  const auto & velocity_cmd = velocity_cmd_;

  observation_formatter_->set_velocity_commands(velocity_command_to_policy_input(velocity_cmd));

  if (auto names_op = rt_interface_names_.try_get(); names_op.has_value())
  {
    observation_formatter_->set_interface_names(names_op.value());
  }

  const std::string left_contact_name = left_contact_sensor_name_ + "/contact_raw";
  const std::string right_contact_name = right_contact_sensor_name_ + "/contact_raw";

  observation_formatter_->update_feet_contacts_from_interfaces(
    interface_data, left_contact_name, right_contact_name);

  if (!default_joint_positions_initialized_)
  {
    default_joint_positions_ = observation_formatter_->extract_joint_positions(interface_data);
    observation_formatter_->set_default_joint_positions(default_joint_positions_);
    default_joint_positions_initialized_ = true;

    stabilization_steps_ = 0;
    onnx_active_steps_ = 0;

    initialize_motor_targets_from_defaults();

    RCLCPP_DEBUG(
      get_node()->get_logger(), "Default positions from sensors (%zu joints)",
      default_joint_positions_.size());
  }

  if (!command_received)
  {
    if (!prev_motor_targets_initialized_ && default_joint_positions_initialized_)
    {
      initialize_motor_targets_from_defaults();
    }

    if (prev_motor_targets_initialized_ && command_interfaces_.size() == motor_targets_.size())
    {
      const size_t write_success_count = write_commands_to_hardware(motor_targets_);
      if (!motor_targets_.empty() && write_success_count == 0)
      {
        RCLCPP_ERROR_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 5000,
          "Failed to write to any command interface");
        return return_type::ERROR;
      }
    }
    return return_type::OK;
  }

  const double actual_control_period = period.seconds();
  // 4 ms tolerance allows typical sim jitter and slight control-loop latency (e.g. 0.016–0.024 s at
  // 50 Hz).
  if (std::abs(actual_control_period - training_control_period_) > 0.004)
  {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 5000,
      "Controller update period (%.4f s) differs from training period (%.4f s). "
      "This can be caused by simulation timing jitter or control loop latency. "
      "If this persists and is not expected, verify that controller_manager update_rate is %.1f "
      "Hz.",
      actual_control_period, training_control_period_, 1.0 / training_control_period_);
  }
  double phase_freq_factor = 1.0 + phase_frequency_factor_offset_;
  observation_formatter_->update_imitation_phase(phase_freq_factor);

  observation_formatter_->set_motor_targets(motor_targets_);
  std::vector<float> model_inputs;
  try
  {
    model_inputs =
      observation_formatter_->format(interface_data, velocity_cmd.base_velocity, previous_action_);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000, "Failed to format observation: %s",
      e.what());
    return return_type::ERROR;
  }

  size_t expected_dim = observation_formatter_->get_observation_dim();
  if (model_inputs.size() != expected_dim)
  {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 5000,
      "Observation size mismatch: got %zu, expected %zu", model_inputs.size(), expected_dim);
    return return_type::ERROR;
  }

  stabilization_steps_++;
  std::vector<double> joint_commands;
  std::vector<double> model_outputs;
  if (stabilization_steps_ < static_cast<size_t>(stabilization_delay_))
  {
    joint_commands = default_joint_positions_;
  }
  else
  {
    if (stabilization_steps_ == static_cast<size_t>(stabilization_delay_))
    {
      RCLCPP_DEBUG(get_node()->get_logger(), "Policy active (blend-in: %d steps)", blend_in_steps_);
      onnx_active_steps_ = 0;
    }

    if (!run_model_inference(model_inputs, model_outputs))
    {
      return return_type::ERROR;
    }
    try
    {
      joint_commands = action_processor_->process(model_outputs, default_joint_positions_);
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "Failed to process model outputs into joint commands: %s", e.what());
      return return_type::ERROR;
    }
    onnx_active_steps_++;
    double blend_factor =
      std::min(1.0, static_cast<double>(onnx_active_steps_) / static_cast<double>(blend_in_steps_));
    apply_blend_in(joint_commands, blend_factor);
    previous_action_ = model_outputs;
  }

  std::vector<double> original_joint_commands = joint_commands;
  const double max_change =
    prev_motor_targets_initialized_ ? max_motor_velocity_ * actual_control_period : 0.0;
  // Ref: mujoco_infer.py lines 221-226 (velocity limits only)
  std::vector<bool> clipped_by_velocity =
    apply_rate_limiting(joint_commands, actual_control_period);
  const std::vector<double> pre_position_limit_commands = joint_commands;
  std::vector<bool> clipped_by_position = apply_position_limiting(joint_commands);

  static int clip_log_counter = 0;
  if (++clip_log_counter % LOG_INTERVAL_CLIP == 0)
  {
    for (size_t i = 0; i < clipped_by_velocity.size(); ++i)
    {
      if (clipped_by_velocity[i])
      {
        RCLCPP_WARN_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 1000,
          "[CLIP] Joint '%s' clipped by VELOCITY limit: requested=%.4f, clamped=%.4f, prev=%.4f, "
          "max_change=%.4f",
          i < joint_names_.size() ? joint_names_[i].c_str() : "unknown", original_joint_commands[i],
          pre_position_limit_commands[i],
          prev_motor_targets_initialized_ ? prev_motor_targets_[i] : 0.0, max_change);
      }
    }
    for (size_t i = 0; i < clipped_by_position.size(); ++i)
    {
      if (clipped_by_position[i])
      {
        RCLCPP_WARN_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 1000,
          "[CLIP] Joint '%s' clipped by POSITION limit: requested=%.4f, clamped=%.4f, "
          "limits=[%.4f, %.4f]",
          i < joint_names_.size() ? joint_names_[i].c_str() : "unknown",
          pre_position_limit_commands[i], joint_commands[i],
          i < joint_position_limits_min_.size() ? joint_position_limits_min_[i] : 0.0,
          i < joint_position_limits_max_.size() ? joint_position_limits_max_[i] : 0.0);
      }
    }
  }

  motor_targets_ = joint_commands;
  double motor_diff = 0.0;  // max |motor_targets - prev_motor_targets|
  if (prev_motor_targets_initialized_ && prev_motor_targets_.size() == motor_targets_.size())
  {
    for (size_t i = 0; i < motor_targets_.size(); ++i)
    {
      motor_diff = std::max(motor_diff, std::abs(motor_targets_[i] - prev_motor_targets_[i]));
    }
  }

  if (update_count_ % LOG_INTERVAL_CONTROL == 0)
  {
    RCLCPP_DEBUG(
      get_node()->get_logger(), "Control step=%zu motor_diff=%.4f vel=[%.2f,%.2f,%.2f]",
      update_count_ + 1, motor_diff, velocity_cmd.base_velocity.linear.x,
      velocity_cmd.base_velocity.linear.y, velocity_cmd.base_velocity.angular.z);
  }

  prev_motor_targets_ = joint_commands;
  const size_t write_success_count = write_commands_to_hardware(joint_commands);
  if (!joint_commands.empty() && write_success_count == 0)
  {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 5000,
      "Failed to write to any command interface");
    return return_type::ERROR;
  }

  update_count_++;

  return return_type::OK;
}

void OnnxPolicyController::initialize_motor_targets_from_defaults()
{
  if (!default_joint_positions_initialized_)
  {
    return;
  }

  motor_targets_ = default_joint_positions_;
  prev_motor_targets_ = default_joint_positions_;
  prev_motor_targets_initialized_ = true;
  observation_formatter_->set_motor_targets(motor_targets_);
}

size_t OnnxPolicyController::write_commands_to_hardware(const std::vector<double> & joint_commands)
{
  size_t write_success_count = 0;
  for (size_t i = 0; i < command_interfaces_.size() && i < joint_commands.size(); ++i)
  {
    double command = joint_commands[i];
    if (
      joint_position_limits_enabled_ && i < joint_position_limits_min_.size() &&
      i < joint_position_limits_max_.size())
    {
      command = std::clamp(command, joint_position_limits_min_[i], joint_position_limits_max_[i]);
    }

    const bool write_success = command_interfaces_[i].set_value(command);
    if (!write_success)
    {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "Failed to set command for joint '%s' to %.6f", joint_names_[i].c_str(), command);
    }
    else
    {
      write_success_count++;
    }
  }
  return write_success_count;
}

void OnnxPolicyController::apply_blend_in(std::vector<double> & joint_commands, double blend_factor)
{
  blend_factor = std::clamp(blend_factor, 0.0, 1.0);
  for (size_t i = 0; i < joint_commands.size() && i < default_joint_positions_.size(); ++i)
  {
    joint_commands[i] =
      (1.0 - blend_factor) * default_joint_positions_[i] + blend_factor * joint_commands[i];
  }
}

std::vector<bool> OnnxPolicyController::apply_rate_limiting(
  std::vector<double> & joint_commands, double control_period)
{
  std::vector<bool> clipped_by_velocity(joint_commands.size(), false);

  if (!prev_motor_targets_initialized_)
  {
    return clipped_by_velocity;
  }

  const double max_change = max_motor_velocity_ * control_period;
  for (size_t i = 0; i < joint_commands.size(); ++i)
  {
    const double original = joint_commands[i];
    joint_commands[i] = std::clamp(
      joint_commands[i], prev_motor_targets_[i] - max_change, prev_motor_targets_[i] + max_change);
    if (joint_commands[i] != original)
    {
      clipped_by_velocity[i] = true;
    }
  }

  return clipped_by_velocity;
}

std::vector<bool> OnnxPolicyController::apply_position_limiting(
  std::vector<double> & joint_commands)
{
  std::vector<bool> clipped_by_position(joint_commands.size(), false);

  if (!joint_position_limits_enabled_)
  {
    return clipped_by_position;
  }

  for (size_t i = 0; i < joint_commands.size(); ++i)
  {
    const double original = joint_commands[i];
    joint_commands[i] =
      std::clamp(joint_commands[i], joint_position_limits_min_[i], joint_position_limits_max_[i]);
    if (joint_commands[i] != original)
    {
      clipped_by_position[i] = true;
    }
  }

  return clipped_by_position;
}

bool OnnxPolicyController::load_model(const std::string & model_path)
{
  try
  {
    policy_ = make_policy(params_.inference_backend, model_path);
    input_shape_ = policy_->input_shape();
    output_shape_ = policy_->output_shape();

    RCLCPP_INFO(
      get_node()->get_logger(), "Model IO shapes (%s): input=%s output=%s",
      params_.inference_backend.c_str(), format_shape_string(input_shape_).c_str(),
      format_shape_string(output_shape_).c_str());

    validate_model_structure();

    RCLCPP_INFO(get_node()->get_logger(), "Model loaded: %s", model_path.c_str());
    model_loaded_ = true;
    return true;
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Failed to load model with %s: %s",
      params_.inference_backend.c_str(), e.what());
    return false;
  }
}

bool OnnxPolicyController::run_model_inference(
  const std::vector<float> & inputs, std::vector<double> & outputs)
{
  outputs.clear();
  if (!model_loaded_ || !policy_)
  {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 5000, "Model not loaded");
    return false;
  }

  try
  {
    policy_->run(inputs, outputs);
    RCLCPP_INFO_ONCE(
      get_node()->get_logger(), "Model IO sizes: input_size=%zu output_size=%zu", inputs.size(),
      outputs.size());
    return true;
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 5000, "Model inference failed: %s",
      e.what());
    outputs.clear();
    return false;
  }
}

std::vector<double> OnnxPolicyController::velocity_command_to_policy_input(
  const ros2_control_demo_example_18::msg::VelocityCommandWithHead & msg)
{
  return {
    msg.base_velocity.linear.x,
    msg.base_velocity.linear.y,
    msg.base_velocity.angular.z,
    msg.neck_pitch,
    msg.head_pitch,
    msg.head_yaw,
    msg.head_roll};
}

void OnnxPolicyController::validate_model_structure()
{
  RCLCPP_DEBUG(get_node()->get_logger(), "Model validation");
  size_t expected_input_size = observation_formatter_->get_observation_dim();
  size_t model_input_size = 1;
  bool has_dynamic_dim = false;
  for (auto dim : input_shape_)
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

  std::string shape_str = format_shape_string(input_shape_);

  RCLCPP_DEBUG(
    get_node()->get_logger(), "Obs dim=%zu input_shape=%s", expected_input_size, shape_str.c_str());

  if (!has_dynamic_dim && model_input_size != expected_input_size)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "MISMATCH: Model input size (%zu) does not match expected observation dimension (%zu). "
      "Please check model or observation formatter configuration.",
      model_input_size, expected_input_size);
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Expected from Open Duck Mini: 3 (gyro) + 3 (accelero) + 7 (commands) "
      "+ %zu (joint_pos) + %zu (joint_vel) + %zu (last_action) + %zu (last_last_action) "
      "+ %zu (last_last_last_action) + %zu (motor_targets) + 2 (feet_contacts) + 2 (phase) = %zu",
      joint_names_.size(), joint_names_.size(), joint_names_.size(), joint_names_.size(),
      joint_names_.size(), joint_names_.size(), expected_input_size);
    throw std::runtime_error("Model input size does not match observation dimension");
  }
  if (model_input_size_ > 0)
  {
    if (static_cast<size_t>(model_input_size_) != expected_input_size)
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Config model_input_size (%d) does not match calculated observation dimension (%zu). "
        "Using calculated value.",
        model_input_size_, expected_input_size);
    }
    else if (!has_dynamic_dim && static_cast<size_t>(model_input_size_) != model_input_size)
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Config model_input_size (%d) does not match model input size (%zu). "
        "Model shape takes precedence.",
        model_input_size_, model_input_size);
    }
    else
    {
      RCLCPP_DEBUG(
        get_node()->get_logger(), "model_input_size=%d matches obs dim", model_input_size_);
    }
  }
  bool has_dynamic_output = false;
  if (!output_shape_.empty())
  {
    for (auto dim : output_shape_)
    {
      if (dim == -1)
      {
        has_dynamic_output = true;
        break;
      }
    }
  }

  if (!has_dynamic_output && !output_shape_.empty())
  {
    int64_t joint_dim = output_shape_.back();
    int64_t total_elements = 1;
    for (auto dim : output_shape_)
    {
      if (dim > 0)
      {
        total_elements *= dim;
      }
    }
    if (
      joint_dim != static_cast<int64_t>(joint_names_.size()) &&
      total_elements != static_cast<int64_t>(joint_names_.size()))
    {
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Model output size (last dim: %ld, total elements: %ld) does not match number of joints "
        "(%zu). "
        "This may cause runtime errors if model outputs don't match joint count.",
        joint_dim, total_elements, joint_names_.size());
    }
    if (model_output_size_ > 0)
    {
      if (static_cast<size_t>(model_output_size_) != joint_names_.size())
      {
        RCLCPP_WARN(
          get_node()->get_logger(),
          "Config model_output_size (%d) does not match number of joints (%zu). "
          "Using actual joint count.",
          model_output_size_, joint_names_.size());
      }
      else if (
        joint_dim != static_cast<int64_t>(model_output_size_) &&
        total_elements != static_cast<int64_t>(model_output_size_))
      {
        RCLCPP_WARN(
          get_node()->get_logger(),
          "Config model_output_size (%d) does not match model output size "
          "(last dim: %ld, total elements: %ld). Model shape takes precedence.",
          model_output_size_, joint_dim, total_elements);
      }
      else
      {
        RCLCPP_DEBUG(
          get_node()->get_logger(), "model_output_size=%d matches joints", model_output_size_);
      }
    }
  }
  else if (has_dynamic_output)
  {
    RCLCPP_DEBUG(get_node()->get_logger(), "Dynamic output - validate at runtime");
    if (model_output_size_ > 0)
    {
      if (static_cast<size_t>(model_output_size_) != joint_names_.size())
      {
        RCLCPP_WARN(
          get_node()->get_logger(),
          "Config model_output_size (%d) does not match number of joints (%zu). "
          "Will validate at runtime.",
          model_output_size_, joint_names_.size());
      }
      else
      {
        RCLCPP_DEBUG(
          get_node()->get_logger(), "model_output_size=%d matches joints", model_output_size_);
      }
    }
  }
}

}  // namespace onnx_policy_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  onnx_policy_controller::OnnxPolicyController, controller_interface::ControllerInterface)
