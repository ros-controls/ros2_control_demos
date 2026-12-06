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

#include "setpoint_characteristic_controller/setpoint_characteristic_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace setpoint_characteristic_controller
{

double interpolate(double x, const std::vector<double> & input, const std::vector<double> & output)
{
  if (x <= input.front())
  {
    return output.front();
  }
  if (x >= input.back())
  {
    return output.back();
  }
  // first breakpoint above x; exists and is not the first one because of the checks above
  const auto upper = std::upper_bound(input.begin(), input.end(), x);
  const auto i = static_cast<size_t>(std::distance(input.begin(), upper));
  const double ratio = (x - input[i - 1]) / (input[i] - input[i - 1]);
  return output[i - 1] + ratio * (output[i] - output[i - 1]);
}

std::string validate_characteristic(
  const std::vector<double> & input, const std::vector<double> & output)
{
  if (input.size() < 2)
  {
    return "'characteristic.input' needs at least two breakpoints";
  }
  if (input.size() != output.size())
  {
    return "'characteristic.input' and 'characteristic.output' differ in size";
  }
  const auto is_finite = [](double v) { return std::isfinite(v); };
  // checked first, as NaN compares false and would pass the increasing check below
  if (
    !std::all_of(input.begin(), input.end(), is_finite) ||
    !std::all_of(output.begin(), output.end(), is_finite))
  {
    return "'characteristic.input' and 'characteristic.output' must be finite";
  }
  if (std::adjacent_find(input.begin(), input.end(), std::greater_equal<double>()) != input.end())
  {
    return "'characteristic.input' must be strictly increasing";
  }
  return "";
}

controller_interface::CallbackReturn SetpointCharacteristicController::on_init()
{
  const auto ret = PassthroughController::on_init();
  if (ret != controller_interface::CallbackReturn::SUCCESS)
  {
    return ret;
  }
  try
  {
    characteristic_param_listener_ = std::make_shared<ParamListener>(get_node());
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn SetpointCharacteristicController::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  characteristic_params_ = characteristic_param_listener_->get_params();
  const auto error = validate_characteristic(
    characteristic_params_.characteristic.input, characteristic_params_.characteristic.output);
  if (!error.empty())
  {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  return PassthroughController::on_configure(previous_state);
}

controller_interface::return_type SetpointCharacteristicController::update_and_write_commands(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  const auto & characteristic = characteristic_params_.characteristic;
  for (size_t i = 0; i < command_interfaces_.size(); ++i)
  {
    const auto reference = ordered_exported_reference_interfaces_[i]->get_optional();
    if (reference.has_value() && !std::isnan(reference.value()))
    {
      const double command =
        interpolate(reference.value(), characteristic.input, characteristic.output);
      RCLCPP_WARN_EXPRESSION(
        get_node()->get_logger(), !command_interfaces_[i].set_value(command),
        "Unable to set the value %f for the command interface: %s", command,
        command_interfaces_[i].get_name().c_str());
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace setpoint_characteristic_controller

PLUGINLIB_EXPORT_CLASS(
  setpoint_characteristic_controller::SetpointCharacteristicController,
  controller_interface::ChainableControllerInterface)
