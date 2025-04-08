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
: controller_interface::ControllerInterface(),
  dt_(0, 0)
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

  // input_ref_.writeFromNonRT(msg);

  hard_limits.resize(params_.joints.size());

  int idx = 0;
  for (const auto & joint : params_.joints) {
    if (!joint_limits::getJointLimits(model.getJoint(joint), hard_limits[idx])) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to get hard limits from URDF");
      return controller_interface::CallbackReturn::ERROR;
    }

    ++idx;
  }

  dt_ = rclcpp::Duration(std::chrono::duration<double, std::milli>(1e3 / this->get_update_rate()));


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

  position_start_ = current_position_;

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<sensor_msgs::msg::JointState>>(
    nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AllegroHandController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  release_interfaces();
  for (auto joint : params_.joints) {
    joint_state_interfaces_[joint_id_[joint]].clear();
  }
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
  t_curr_ = get_node()->get_clock()->now().seconds() - t_start_;

  interpolate(t_curr_);

  for (const auto & joint : params_.joints) {
    position_interpolated_[joint_id_[joint]] = std::clamp(
      position_interpolated_[joint_id_[joint]], hard_limits[joint_id_[joint]].min_position + eps_,
      hard_limits[joint_id_[joint]].max_position - eps_);
  }
  bhand_->SetJointDesiredPosition(position_interpolated_.data());

  for (const auto & joint : params_.joints) {
    current_position_[joint_id_[joint]] =
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_optional().value();
  }
  bhand_->SetJointPosition(current_position_.data());

  double * x_, * y_, * z_;
  x_ = new double[4];
  y_ = new double[4];
  z_ = new double[4];

  bhand_->GetFKResult(x_, y_, z_);

  bhand_->UpdateControl(frame * ALLEGRO_CONTROL_TIME_INTERVAL);
  bhand_->GetJointTorque(desired_torque_.data());

  for (const auto & joint : params_.joints) {
    desired_torque_[joint_id_[joint]] = std::clamp(
      desired_torque_[joint_id_[joint]], -0.7,
      0.7);
  }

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

  for (const auto & joint : params_.joints) {
    position_start_[joint_id_[joint]] =
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_optional().value();
  }

  t_start_ = get_node()->get_clock()->now().seconds();
  compute_trajectory_params();

}

void AllegroHandController::compute_trajectory_params()
{
  t_acc_ = 0.0;

  t_flat_ = 0.0;

  // Computing timing parameters of position trajectory
  if (desired_position_ != position_start_) {
    double maxDiff = std::abs(desired_position_[0] - position_start_[0]);

    for (size_t i = 1; i < position_start_.size(); ++i) {
      double currentDiff = std::abs(desired_position_[i] - position_start_[i]);
      if (currentDiff > maxDiff) {
        maxDiff = currentDiff;
        maxDiffIndex_ = i;
      }
    }

    a_max_ = v_max / (2 * dt_.seconds());
    t_acc_ = v_max / a_max_;

    t_flat_ =
      (std::abs(desired_position_[maxDiffIndex_] - position_start_[maxDiffIndex_]) - v_max *
      t_acc_) /
      v_max;
  }
}

void AllegroHandController::interpolate(double t_curr)
{
  if (desired_position_ == position_start_) {
    position_interpolated_ = desired_position_;
    return;
  }

  double s = 0.0;

  for (auto joint : params_.joints) {
    if (t_curr < t_acc_) {
      s = 0.5 * a_max_ * t_curr * t_curr;
    } else if (t_curr >= t_acc_ && t_curr < t_acc_ + t_flat_) {
      s = v_max *
        (std::abs(desired_position_[joint_id_[joint]] - position_start_[joint_id_[joint]])) /
        (std::abs(desired_position_[maxDiffIndex_] - position_start_[maxDiffIndex_])) *
        (t_curr - t_acc_ / 2);

    } else if (t_curr >= t_acc_ + t_flat_ && t_curr < t_flat_ + 2 * t_acc_) {
      s = std::abs(desired_position_[joint_id_[joint]] - position_start_[joint_id_[joint]]) -
        0.5 * a_max_ *
        (t_flat_ + 2 * t_acc_ - t_curr) *
        (t_flat_ + 2 * t_acc_ - t_curr);
    } else {
      s = std::abs(desired_position_[joint_id_[joint]] - position_start_[joint_id_[joint]]);
    }

    position_interpolated_[joint_id_[joint]] = position_start_[joint_id_[joint]] + copysign(
      1.0,
      desired_position_[
        joint_id_[joint]] - position_start_[joint_id_[joint]]) * s;
  }
}

}  // namespace allegro_hand_controller
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_controller::AllegroHandController,
  controller_interface::ControllerInterface)
