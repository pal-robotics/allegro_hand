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
#include "rclcpp/node.hpp"


#include "allegro_hand_controller/allegro_hand_controller.hpp"
namespace allegro_hand_controller
{
using std::placeholders::_1;


AllegroHandController::AllegroHandController()
: controller_interface::ControllerInterface()
{
  state_interface_names_.resize(kTotalDegreesOfFreedom);
}

controller_interface::CallbackReturn AllegroHandController::on_init()
{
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
  for (const auto & joint_name : joint_names_) {
    conf.names.push_back(joint_name + "/effort");
  }
  return conf;
}

controller_interface::InterfaceConfiguration
AllegroHandController::state_interface_configuration()
const
{
  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  conf.names.reserve(3 * params_.joints.size());
  for (const auto & joint_name : params_.joints) {
    for (int i = 0; i < 3; i++) {
      conf.names.push_back(state_interface_names_[joint_id_.at(joint_name)][i]);
    }
  }
  return conf;
}

controller_interface::CallbackReturn AllegroHandController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!param_listener_) {
    RCLCPP_ERROR(rclcpp::get_logger("node "), "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (params_.joints.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("node "), "Joint name cannot be empty");
    return controller_interface::CallbackReturn::ERROR;
  } else if (params_.joints.size() != kTotalDegreesOfFreedom) {
    RCLCPP_ERROR(
      rclcpp::get_logger(
        "node "), "This controller should have %d joints", kTotalDegreesOfFreedom);
    return controller_interface::CallbackReturn::ERROR;
  }
  command_interfaces_.reserve(params_.joints.size());
  joint_state_interfaces_.resize(params_.joints.size());


  Interfaces pos_iface = Interfaces::position;
  Interfaces vel_iface = Interfaces::velocity;
  Interfaces eff_iface = Interfaces::effort;

  joint_names_ = params_.joints;

  for (size_t i = 0; i < joint_names_.size(); ++i) {
    joint_id_.insert(std::make_pair(joint_names_[i], i));
    state_interface_names_[i].resize(3);

    state_interface_names_[i][pos_iface] = joint_names_[i] + "/position";
    state_interface_names_[i][vel_iface] = joint_names_[i] + "/velocity";
    state_interface_names_[i][eff_iface] = joint_names_[i] + "/effort";
    current_position_[i] = 0.0;
    desired_position_[i] = 0.0;
    desired_torque_[i] = 0.0;
  }

  if (params_.which_hand == "left") {
    bhand_ = std::unique_ptr<BHand>(bhCreateLeftHand());
  } else {
    bhand_ = std::unique_ptr<BHand>(bhCreateRightHand());
  }
  bhand_->SetTimeInterval(ALLEGRO_CONTROL_TIME_INTERVAL);
  bhand_->SetMotionType(eMotionType_NONE);
  bhand_->SetMotionType(eMotionType_JOINT_PD);
  Array Kp;
  Array Kd;
  for (const auto & joint : params_.joints) {
    const auto & gains = params_.gains.joints_map.at(joint);

    Kp[joint_id_[joint]] = gains.p;
    Kd[joint_id_[joint]] = gains.d;
  }
  bhand_->SetGainsEx(Kp.data(), Kd.data());

  // Adding joint limits
  const std::string urdf = get_robot_description();

  urdf::Model model;
  if (!model.initString(urdf)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse URDF");
    return controller_interface::CallbackReturn::ERROR;
  }

  //input_ref_.writeFromNonRT(msg);

  hard_limits.resize(params_.joints.size());

  int idx = 0;
  for (const auto & joint : params_.joints) {

    if (!joint_limits::getJointLimits(model.getJoint(joint), hard_limits[idx])) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to get hard limits from URDF");
      return controller_interface::CallbackReturn::ERROR;
    }

    ++idx;
  }

  // callback to set desire joint position
  joint_cmd_sub_ =
    get_node()->create_subscription<sensor_msgs::msg::JointState>(
    "allegro_" + params_.which_hand + "_hand/joint_cmd", 1,
    std::bind(&AllegroHandController::setJointCallback, this, _1));
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AllegroHandController::on_activate(
  const rclcpp_lifecycle::State &)
{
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
  for (const auto & joint : params_.joints) {
    current_position_[joint_id_[joint]] =
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_optional().value();

    desired_position_[joint_id_[joint]] = current_position_[joint_id_[joint]];
  }

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<sensor_msgs::msg::JointState>>(
    nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AllegroHandController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    if (!command_interfaces_[i].set_value(0.0)) {   // Set effort to 0 to deactivate
      RCLCPP_ERROR(
        this->get_node()->get_logger(), "Failed to reset command value for joint %s",
        joint_names_[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<sensor_msgs::msg::JointState>>(
    nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type AllegroHandController::update(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  for (const auto & joint : params_.joints) {
    desired_position_[joint_id_[joint]] = std::clamp(
      desired_position_[joint_id_[joint]], hard_limits[joint_id_[joint]].min_position + eps_,
      hard_limits[joint_id_[joint]].max_position - eps_);
  }
  bhand_->SetJointDesiredPosition(desired_position_.data());

  for (const auto & joint : params_.joints) {
    current_position_[joint_id_[joint]] =
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_optional().value();
  }
  bhand_->SetJointPosition(current_position_.data());
  bhand_->UpdateControl(frame * ALLEGRO_CONTROL_TIME_INTERVAL);
  bhand_->GetJointTorque(desired_torque_.data());
  for (const auto & joint : params_.joints) {
    if (!command_interfaces_[joint_id_[joint]].set_value(desired_torque_[joint_id_[joint]])) {
      RCLCPP_ERROR(
        this->get_node()->get_logger(), "Failed to set command value for joint %s",
        joint.c_str());
      return controller_interface::return_type::ERROR;
    }
  }

  frame++;

  return controller_interface::return_type::OK;
}

// Called when a desired joint position message is received
void AllegroHandController::setJointCallback(sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
  for (int i = 0; i < kTotalDegreesOfFreedom; i++) {
    desired_position_[i] = msg->position[i];
  }
}


}  // namespace allegro_hand_controller
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_controller::AllegroHandController,
  controller_interface::ControllerInterface)
