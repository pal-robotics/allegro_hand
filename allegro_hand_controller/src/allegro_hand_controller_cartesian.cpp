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
#include "kdl/chainfksolver.hpp"
#include "kdl/chain.hpp"
#include "kdl/chainjnttojacsolver.hpp"
#include "kdl/chainfksolverpos_recursive.hpp"
#include "kdl_parser/kdl_parser.hpp"
#include "kdl/chainiksolver.hpp"
#include "kdl/chainiksolverpos_lma.hpp"

#include "tf2_kdl/tf2_kdl.hpp"
#include "tf2/transform_datatypes.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "allegro_hand_controller/allegro_hand_controller_cartesian.hpp"
namespace allegro_hand_controller
{
using std::placeholders::_1;


AllegroHandControllerCartesian::AllegroHandControllerCartesian()
: controller_interface::ControllerInterface(),
  dt_(0, 0)
{
  state_interface_names_.resize(kTotalDegreesOfFreedom);
  desired_thumb_.resize(3);
  desired_finger_1_.resize(3);
  desired_finger_2_.resize(3);
  desired_finger_3_.resize(3);
  desired_fingertip_.resize(4);
  position_start_.resize(4);
  position_interpolated_.resize(4);
}

controller_interface::CallbackReturn AllegroHandControllerCartesian::on_init()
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
AllegroHandControllerCartesian::command_interface_configuration()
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
AllegroHandControllerCartesian::state_interface_configuration()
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

controller_interface::CallbackReturn AllegroHandControllerCartesian::on_configure(
  const rclcpp_lifecycle::State &)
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
  bhand_->SetMotionType(eMotionType_FINGERTIP_MOVING);
  Array Kp;
  Array Kd;
  for (const auto & joint : params_.joints) {
    const auto & gains = params_.gains.joints_map.at(joint);

    Kp[joint_id_[joint]] = gains.p;
    Kd[joint_id_[joint]] = gains.d;
  }
  bhand_->SetGainsEx(Kp.data(), Kd.data());

  bhand_->SetJointPosition(current_position_.data());

  double * x_, * y_, * z_;
  x_ = new double[4];
  y_ = new double[4];
  z_ = new double[4];


  bhand_->GetFKResult(x_, y_, z_);

  // This order is necessary to make bhand work
  for (auto finger : finger_name_) {
    if (finger == "finger_1") {
      finger_id_.insert(std::make_pair(finger, 0));
    } else if (finger == "finger_2") {
      finger_id_.insert(std::make_pair(finger, 1));
    } else if (finger == "finger_3") {
      finger_id_.insert(std::make_pair(finger, 2));
    } else if (finger == "thumb") {
      finger_id_.insert(std::make_pair(finger, 3));
    } else {
      RCLCPP_ERROR(
        this->get_node()->get_logger(), "Finger name %s is not valid", finger.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 1: x: %f, y: %f, z: %f", x_[0], y_[0], z_[0]);

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 2: x: %f, y: %f, z: %f", x_[1], y_[1], z_[1]);

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 3: x: %f, y: %f, z: %f", x_[2], y_[2], z_[2]);

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger Thumb: x: %f, y: %f, z: %f", x_[3], y_[3], z_[3]);


  for (auto finger : finger_name_) {
    desired_fingertip_[finger_id_[finger]][axes::x] = x_[finger_id_[finger]];
    desired_fingertip_[finger_id_[finger]][axes::y] = y_[finger_id_[finger]];
    desired_fingertip_[finger_id_[finger]][axes::z] = z_[finger_id_[finger]];

    RCLCPP_INFO(
      this->get_node()->get_logger(), "Finger %s: x: %f, y: %f, z: %f", finger.c_str(),
      desired_fingertip_[finger_id_[finger]][axes::x],
      desired_fingertip_[finger_id_[finger]][axes::y],
      desired_fingertip_[finger_id_[finger]][axes::z]);
  }

  position_start_ = desired_fingertip_;

  dt_ = rclcpp::Duration(std::chrono::duration<double, std::milli>(1e3 / this->get_update_rate()));

  // callback to set desire joint position
  joint_cmd_sub_ =
    get_node()->create_subscription<allegro_msgs::msg::MoveFingertipCmd>(
    "/allegroHand/fingertip_cmd", 1,
    std::bind(&AllegroHandControllerCartesian::setFingerTipCallback, this, _1));
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type AllegroHandControllerCartesian::update(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{

  for (const auto & joint : params_.joints) {
    current_position_[joint_id_[joint]] =
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_value();
  }
  double * x_, * y_, * z_;
  x_ = new double[4];
  y_ = new double[4];
  z_ = new double[4];

  params_ = param_listener_->get_params();
  Array Kp;
  Array Kd;
  for (const auto & joint : params_.joints) {
    const auto & gains = params_.gains.joints_map.at(joint);


    Kp[joint_id_[joint]] = gains.p;
    Kd[joint_id_[joint]] = gains.d;
  }


  bhand_->SetGainsEx(Kp.data(), Kd.data());

  bhand_->SetJointPosition(current_position_.data());

  bhand_->GetFKResult(x_, y_, z_);


  if (cmd_received == true) {

    RCLCPP_INFO(
      this->get_node()->get_logger(), "Finger 1: x: %f, y: %f, z: %f", desired_finger_1_[0],
      desired_finger_1_[1], desired_finger_1_[2]);

    RCLCPP_INFO(
      this->get_node()->get_logger(), "Finger 2: x: %f, y: %f, z: %f",
      desired_finger_2_[0], desired_finger_2_[1], desired_finger_2_[2]);

    RCLCPP_INFO(
      this->get_node()->get_logger(), "Finger 3: x: %f, y: %f, z: %f",
      desired_finger_3_[0], desired_finger_3_[1],
      desired_finger_3_[2]);

    RCLCPP_INFO(
      this->get_node()->get_logger(), "Finger Thumb: x: %f, y: %f, z: %f",
      desired_thumb_[0], desired_thumb_[1],
      desired_thumb_[2]);

    cmd_received = false;
  }

  double set_xyz_0[3] = {desired_finger_1_[0], desired_finger_1_[1], desired_finger_1_[2]};
  double set_xyz_1[3] = {desired_finger_2_[0], desired_finger_2_[1], desired_finger_2_[2]};
  double set_xyz_2[3] = {desired_finger_3_[0], desired_finger_3_[1], desired_finger_3_[2]};
  double set_xyz_3[3] = {desired_thumb_[0], desired_thumb_[1], desired_thumb_[2]};
  bhand_->MoveFingerTip(set_xyz_0, set_xyz_1, set_xyz_2, set_xyz_3);


  bhand_->UpdateControl(frame * ALLEGRO_CONTROL_TIME_INTERVAL);
  bhand_->GetJointTorque(desired_torque_.data());

  for (const auto & joint : params_.joints) {
    command_interfaces_[joint_id_[joint]].set_value(desired_torque_[joint_id_[joint]]);

  }

  frame++;

  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn AllegroHandControllerCartesian::on_activate(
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
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_value();

    desired_position_[joint_id_[joint]] = current_position_[joint_id_[joint]];
  }

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<sensor_msgs::msg::JointState>>(
    nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AllegroHandControllerCartesian::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);   // Set effort to 0 to deactivate
  }

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<sensor_msgs::msg::JointState>>(
    nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

// Called when a desired fingertip position message is received
void AllegroHandControllerCartesian::setFingerTipCallback(
  allegro_msgs::msg::MoveFingertipCmd::ConstSharedPtr msg)
{
  desired_fingertip_[finger_id_["thumb"]][axes::x] = msg->gripper_thumb_finger_tip_link.data[0];
  desired_fingertip_[finger_id_["thumb"]][axes::y] = msg->gripper_thumb_finger_tip_link.data[1];
  desired_fingertip_[finger_id_["thumb"]][axes::z] = msg->gripper_thumb_finger_tip_link.data[2];

  desired_fingertip_[finger_id_["finger_1"]][axes::x] = msg->gripper_finger_1_tip_link.data[0];
  desired_fingertip_[finger_id_["finger_1"]][axes::y] = msg->gripper_finger_1_tip_link.data[1];
  desired_fingertip_[finger_id_["finger_1"]][axes::z] = msg->gripper_finger_1_tip_link.data[2];

  desired_fingertip_[finger_id_["finger_2"]][axes::x] = msg->gripper_finger_2_tip_link.data[0];
  desired_fingertip_[finger_id_["finger_2"]][axes::y] = msg->gripper_finger_2_tip_link.data[1];
  desired_fingertip_[finger_id_["finger_2"]][axes::z] = msg->gripper_finger_2_tip_link.data[2];

  desired_fingertip_[finger_id_["finger_3"]][axes::x] = msg->gripper_finger_3_tip_link.data[0];
  desired_fingertip_[finger_id_["finger_3"]][axes::y] = msg->gripper_finger_3_tip_link.data[1];
  desired_fingertip_[finger_id_["finger_3"]][axes::z] = msg->gripper_finger_3_tip_link.data[2];

  for (const auto & joint : params_.joints) {
    current_position_[joint_id_[joint]] =
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_value();
  }

  bhand_->SetJointPosition(current_position_.data());

  double * x_, * y_, * z_;
  x_ = new double[4];
  y_ = new double[4];
  z_ = new double[4];


  bhand_->GetFKResult(x_, y_, z_);

  for (auto finger : finger_name_) {
    position_start_[finger_id_[finger]][axes::x] = x_[finger_id_[finger]];
    position_start_[finger_id_[finger]][axes::y] = y_[finger_id_[finger]];
    position_start_[finger_id_[finger]][axes::z] = z_[finger_id_[finger]];
  }

  first_pos = true;
  cmd_received = true;

}

void AllegroHandControllerCartesian::compute_trajectory_params()
{
  t_acc_ = 0.0;
  t_flat_ = 0.0;
  a_max_ = 0.0;

  // Computing timing parameters of position trajectory
  if (desired_fingertip_ != position_start_) {

    int maxDiffIndex = 0;
    double maxDiff = (desired_fingertip_[0] - position_start_[0]).norm();

    for (int i = 1; i < 4; i++) {
      double currentDiff = (desired_fingertip_[i] - position_start_[i]).norm();
      if (currentDiff > maxDiff) {
        maxDiff = currentDiff;
        maxDiffIndex = i;
      }
    }


    a_max_ = v_max / ( 2 * dt_.seconds());
    t_acc_ = v_max / a_max_;
    t_flat_ =
      ((desired_fingertip_[maxDiffIndex] - position_start_[maxDiffIndex]).norm() - v_max *
      t_acc_) / v_max;

    scale_traj_ = (desired_fingertip_[maxDiffIndex] - position_start_[maxDiffIndex]).norm();

  }

}


void AllegroHandControllerCartesian::interpolate(double t_curr)
{

  // Check if the trajectory is already reached
  if (desired_fingertip_ == position_start_) {
    position_interpolated_ = desired_fingertip_;
    return;
  }

  double s = 0;

  // Computing the trajectory based on the current interpolation time
  for (auto finger : finger_name_) {
    double scale_ =
      (desired_fingertip_[finger_id_[finger]] - position_start_[finger_id_[finger]]).norm() /
      scale_traj_;
    if (t_curr < t_acc_) {
      s = 0.5 * a_max_ * t_curr * t_curr;
    } else if (t_curr >= t_acc_ && t_curr < t_acc_ + t_flat_) {
      s = v_max * scale_ * (t_curr - t_acc_ / 2 );
    } else if (t_curr >= t_acc_ + t_flat_ && t_curr < t_flat_ + 2 * t_acc_) {
      s = (desired_fingertip_[finger_id_[finger]] - position_start_[finger_id_[finger]]).norm() -
        0.5 * a_max_ *
        (t_flat_ + 2 * t_acc_ - t_curr) *
        (t_flat_ + 2 * t_acc_ - t_curr);
    } else {
      s = (desired_fingertip_[finger_id_[finger]] - position_start_[finger_id_[finger]]).norm();
    }

    position_interpolated_[finger_id_[finger]] = position_start_[finger_id_[finger]] + s *
      (desired_fingertip_[finger_id_[finger]] - position_start_[finger_id_[finger]]) /
      (desired_fingertip_[finger_id_[finger]] - position_start_[finger_id_[finger]]).norm();

  }

}


}  // namespace allegro_hand_controller
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_controller::AllegroHandControllerCartesian,
  controller_interface::ControllerInterface)
