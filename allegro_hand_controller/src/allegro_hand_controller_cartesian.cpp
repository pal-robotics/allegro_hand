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
: allegro_hand_controller::AllegroHandController()
{
  desired_thumb_.resize(3);
  desired_finger_1_.resize(3);
  desired_finger_2_.resize(3);
  desired_finger_3_.resize(3);
}

controller_interface::CallbackReturn AllegroHandControllerCartesian::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{

  // callback to set desire joint position
  joint_cmd_sub_ =
    get_node()->create_subscription<allegro_msgs::msg::MoveFingertipCmd>(
    "/allegroHand/fingertip_cmd", 1,
    std::bind(&AllegroHandControllerCartesian::setJointCallback, this, _1));
  return AllegroHandController::on_configure(previous_state);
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

    RCLCPP_INFO(
      this->get_node()->get_logger(), "Kp for joint %s : %f ", joint.c_str(), Kp[joint_id_[joint]]);
  }


  bhand_->SetGainsEx(Kp.data(), Kd.data());

  bhand_->SetJointPosition(current_position_.data());

  bhand_->GetFKResult(x_, y_, z_);
  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 1: x: %f, y: %f, z: %f", x_[0], y_[0], z_[0]);

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 2: x: %f, y: %f, z: %f", x_[1], y_[1], z_[1]);

  RCLCPP_INFO(this->get_node()->get_logger(), "Finger 3: x: %f, y: %f, z: %f", x_[2], y_[2], z_[2]);

  RCLCPP_INFO(this->get_node()->get_logger(), "Finger 4: x: %f, y: %f, z: %f", x_[3], y_[3], z_[3]);

  double set_xyz_0[3] = {x_[0], y_[0], z_[0]};
  double set_xyz_1[3] = {x_[1], y_[1], z_[1]};
  double set_xyz_2[3] = {x_[2], y_[2], z_[2]};
  double set_xyz_3[3] = {x_[3], y_[3], z_[3]};
  bhand_->MoveFingerTip(set_xyz_0, set_xyz_1, set_xyz_2, set_xyz_3);


  bhand_->UpdateControl(frame * ALLEGRO_CONTROL_TIME_INTERVAL);
  bhand_->GetJointTorque(desired_torque_.data());

  for (const auto & joint : params_.joints) {
    command_interfaces_[joint_id_[joint]].set_value(desired_torque_[joint_id_[joint]]);

  }

  frame++;

  return controller_interface::return_type::OK;
}

// Called when a desired fingertip position message is received
void AllegroHandControllerCartesian::setJointCallback(
  allegro_msgs::msg::MoveFingertipCmd::ConstSharedPtr msg)
{
  desired_thumb_[0] = msg->gripper_thumb_finger_tip_link.data[0];
  desired_thumb_[1] = msg->gripper_thumb_finger_tip_link.data[1];
  desired_thumb_[2] = msg->gripper_thumb_finger_tip_link.data[2];

  desired_finger_1_[0] = msg->gripper_finger_1_tip_link.data[0];
  desired_finger_1_[1] = msg->gripper_finger_1_tip_link.data[1];
  desired_finger_1_[2] = msg->gripper_finger_1_tip_link.data[2];

  desired_finger_2_[0] = msg->gripper_finger_2_tip_link.data[0];
  desired_finger_2_[1] = msg->gripper_finger_2_tip_link.data[1];
  desired_finger_2_[2] = msg->gripper_finger_2_tip_link.data[2];

  desired_finger_3_[0] = msg->gripper_finger_3_tip_link.data[0];
  desired_finger_3_[1] = msg->gripper_finger_3_tip_link.data[1];
  desired_finger_3_[2] = msg->gripper_finger_3_tip_link.data[2];

}


}  // namespace allegro_hand_controller
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_controller::AllegroHandControllerCartesian,
  controller_interface::ControllerInterface)
