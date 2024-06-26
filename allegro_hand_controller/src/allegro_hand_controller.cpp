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
    dof_ = param_listener_.joints.size();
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

  if (dof_ == 0) {
    fprintf(
      stderr,
      "During ros2_control interface configuration, degrees of freedom is not valid;"
      " it should be positive. Actual DOF is %u\n",
      dof_);
    std::exit(EXIT_FAILURE);
  }
  conf.names.reserve(dof_ * param_listener_.command_interfaces.size());
  for (const auto & joint_name : command_joint_names_) {
    for (const auto & interface_type : params_.command_interfaces) {
      conf.names.push_back(joint_name + "/" + interface_type);
    }
  }
  return conf;
}

controller_interface::InterfaceConfiguration AllegroHandController::state_interface_configuration()
const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(dof_ * params_.state_interfaces.size());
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


  // Checking that the controller is not being used in simulation
  bool use_sim_time = this->get_node()->get_parameter("use_sim_time").as_bool();
  if (use_sim_time) {
    RCLCPP_ERROR(
      this->get_node()->get_logger(),
      "Inertia Shaping Effort control cannot be used in simulation");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!param_listener_) {
    RCLCPP_ERROR(get_node()->get_logger(), "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (params_.joints.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Joint name cannot be empty");
    return controller_interface::CallbackReturn::ERROR;
  } else if (params_.joints.size() != 2) {
    RCLCPP_ERROR(get_node()->get_logger(), "This controller should have 2 joints");
    return CallbackReturn::ERROR;
  }

  joint_names_ = params_.joints;

  Interfaces pos_iface = Interfaces::position;
  Interfaces vel_iface = Interfaces::velocity;
  Interfaces eff_iface = Interfaces::effort;


}

controller_interface::CallbackReturn InertiaShapingDifferentialEffortAnalyticDOBControl::on_activate(
  const rclcpp_lifecycle::State &)
{
  // Ordering state interface for each joint
  for (const auto & joint : params_.joints) {
    if (
      !controller_interface::get_ordered_interfaces(
        state_interfaces_, state_interface_names_[joint_id_[joint]], std::string(""),
        joint_state_interfaces_[joint_id_[joint]]))
    {
      RCLCPP_ERROR(
        this->get_node()->get_logger(), "Expected %zu state interfaces, got %zu",
        state_interface_names_[joint_id_[joint]].size(),
        joint_state_interfaces_[joint_id_[joint]].size());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<DataType>>(nullptr);


  return controller_interface::CallbackReturn::SUCCESS;

}

controller_interface::CallbackReturn InertiaShapingDifferentialEffortAnalyticDOBControl::
on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);
  }

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<DataType>>(nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

void InertiaShapingDifferentialEffortAnalyticDOBControl::updateParams()
{
  if (params_listener->is_old(params_)) {
    params_ = params_listener->get_params();
  }

}


controller_interface::return_type AllegroHandController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  rclcpp::Duration prev_period = period;
  previous_update_timestamp_ = time;

  return controller_interface::return_type::OK;
}

}  // namespace allegro_hand_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_controller::AllegroHandController,
  controller_interface::ControllerInterface)
