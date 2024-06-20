// Copyright (c) 2024 PAL Robotics S.L. All rights reserved.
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

#include "rclcpp/node_options.hpp"

#include "allegro_hand_controller/allegro_hand_controller.hpp"

namespace allegro_hand_controller
{

AllegroHandController::AllegroHandController()
: controller_interface::ControllerInterface()
{}

controller_interface::CallbackReturn AllegroHandController::on_init()
{
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AllegroHandController::command_interface_configuration()
const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  return controller_interface::InterfaceConfiguration{
    controller_interface::interface_configuration_type::INDIVIDUAL,
    {"joint1/position", "joint2/position",
      "joint3/position", "joint4/position"}  // Example joint names
  };
}

controller_interface::InterfaceConfiguration AllegroHandController::state_interface_configuration()
const
{
  // Configure the state interfaces
  return controller_interface::InterfaceConfiguration{
    controller_interface::interface_configuration_type::INDIVIDUAL,
    {"joint1/position", "joint2/position",
      "joint3/position", "joint4/position"}  // Example joint names
  };
}

controller_interface::return_type AllegroHandController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  // Implement the control logic here
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    double command = state_interfaces_[i].get_value() * 1.0;  // Example control logic
    command_interfaces_[i].set_value(command);
  }
  return controller_interface::return_type::OK;
}

}  // namespace allegro_hand_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_controller::AllegroHandController,
  controller_interface::ControllerInterface)
