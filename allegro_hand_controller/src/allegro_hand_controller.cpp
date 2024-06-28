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
#include "controller_interface/helpers.hpp"

#include "allegro_hand_controller/allegro_hand_controller.hpp"

namespace allegro_hand_controller
{

AllegroHandController::AllegroHandController()
: controller_interface::ControllerInterface()
{}

controller_interface::CallbackReturn AllegroHandController::on_init()
{
  auto_declare<bool>("use_sim_time", false);
  try {
    param_listener_ =
      std::make_shared<allegro_hand_controller_parameters::ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
AllegroHandController::command_interface_configuration()
const
{
  std::vector<std::string> command_interfaces_config_names;

  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto & joint_name : command_joint_names_) {
    for (const auto & interface_type : params_.command_interfaces) {
      conf.names.push_back(joint_name + "/" + interface_type);
    }
  }
  return conf;
}

controller_interface::InterfaceConfiguration
AllegroHandController::state_interface_configuration()
const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(3 * params_.state_interfaces.size());
  for (const auto & joint_name : params_.joints) {
    for (const auto & interface_type : params_.state_interfaces) {
      conf.names.push_back(joint_name + "/" + interface_type);
    }
  }
  return conf;
}

controller_interface::CallbackReturn AllegroHandController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  command_interfaces_.reserve(1);
  state_interfaces_.reserve(3);
  if (!param_listener_) {
    RCLCPP_ERROR(rclcpp::get_logger("node"), "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (params_.joints.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("node"), "Joint name cannot be empty");
    return controller_interface::CallbackReturn::ERROR;
  } else if (params_.joints.size() != 2) {
    RCLCPP_ERROR(rclcpp::get_logger("node"), "This controller should have 2 joints");
    return controller_interface::CallbackReturn::ERROR;
  }

  joint_names_ = params_.joints;

  Interfaces pos_iface = Interfaces::position;
  Interfaces vel_iface = Interfaces::velocity;
  Interfaces eff_iface = Interfaces::effort;

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AllegroHandController::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
  ordered_state_interfaces;

  if (
    !controller_interface::get_ordered_interfaces(
      state_interfaces_, state_interface_names_, std::string(""), ordered_state_interfaces) )
  {
    RCLCPP_ERROR(
      this->get_node()->get_logger(), "Expected %zu state interfaces, got %zu",
      state_interface_names_.size(), ordered_state_interfaces.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<FloatType>>(nullptr);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AllegroHandController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);  // Set effort to 0 to deactivate
  }

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<FloatType>>(nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

// void AllegroHandController::updateParams()
// {
//   if (params_listener->is_old(params_)) {
//     params_ = params_listener->get_params();
//   }

// }


// controller_interface::return_type AllegroHandController::update(
//   const rclcpp::Time & time,
//   const rclcpp::Duration & period)
// {
//   rclcpp::Duration prev_period = period;
//   previous_update_timestamp_ = time;

//   return controller_interface::return_type::OK;
// }

}  // namespace allegro_hand_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_controller::AllegroHandController,
  controller_interface::ControllerInterface)
