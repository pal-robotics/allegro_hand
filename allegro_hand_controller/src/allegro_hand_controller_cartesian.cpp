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

  //if (params_.which_hand == "left") {
  bhand_ = std::unique_ptr<BHand>(bhCreateLeftHand());
  /*} else {
    bhand_ = std::unique_ptr<BHand>(bhCreateRightHand());
  }*/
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

  if (tree_.getNrOfJoints() == 0) {
    RCLCPP_DEBUG(rclcpp::get_logger("node "), "Reading tree from robot_description...");
    if (!kdl_parser::treeFromString(this->get_robot_description(), tree_)) {
      RCLCPP_ERROR(rclcpp::get_logger("node "), "Failed to construct kdl tree!");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  bool success = tree_.getChain(
    "gripper_palm_link", "gripper_thumb_finger_tip_link",
    chain_);

  bool success1 = tree_.getChain(
    "gripper_palm_link", "gripper_finger_1_tip_link",
    chain2_);

  bool success2 = tree_.getChain(
    "gripper_palm_link", "gripper_finger_2_tip_link",
    chain3_);

  bool success3 = tree_.getChain(
    "gripper_palm_link", "gripper_finger_3_tip_link",
    chain4_);

  if (!success) {
    RCLCPP_ERROR(
      rclcpp::get_logger("node "), "Couldn't create chain from %s to %s.",
      "gripper_palm_link", "gripper_thumb_finger_tip_link");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!success1) {
    RCLCPP_ERROR(
      rclcpp::get_logger("node "), "Couldn't create chain from %s to %s.",
      "gripper_palm_link", "gripper_finger_1_tip_link");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!success2) {
    RCLCPP_ERROR(
      rclcpp::get_logger("node "), "Couldn't create chain from %s to %s.",
      "gripper_palm_link", "gripper_finger_2_tip_link");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!success3) {
    RCLCPP_ERROR(
      rclcpp::get_logger("node "), "Couldn't create chain from %s to %s.",
      "gripper_palm_link", "gripper_finger_3_tip_link");
    return controller_interface::CallbackReturn::ERROR;
  }

  pose_solver_.reset(new KDL::ChainFkSolverPos_recursive(chain_));
  jac_solver_.reset(new KDL::ChainJntToJacSolver(chain_));
  pose_solver2_.reset(new KDL::ChainFkSolverPos_recursive(chain2_));
  pose_solver3_.reset(new KDL::ChainFkSolverPos_recursive(chain3_));
  pose_solver4_.reset(new KDL::ChainFkSolverPos_recursive(chain4_));

  // callback to set desire joint position
  joint_cmd_sub_ =
    get_node()->create_subscription<sensor_msgs::msg::JointState>(
    "allegroHand/joint_cmd", 1,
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
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_value();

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
    command_interfaces_[i].set_value(0.0);   // Set effort to 0 to deactivate
  }

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<sensor_msgs::msg::JointState>>(
    nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type AllegroHandController::update(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  //bhand_->SetJointDesiredPosition(desired_position_.data());

  KDL::JntArray jnt_pos(4);

  jnt_pos(0) =
    joint_state_interfaces_[joint_id_["gripper_thumb_rotatory_joint"]][Interfaces::position].get().
    get_value();
  jnt_pos(1) =
    joint_state_interfaces_[joint_id_["gripper_thumb_flexor_1_joint"]][Interfaces::position].get().
    get_value();
  jnt_pos(2) =
    joint_state_interfaces_[joint_id_["gripper_thumb_flexor_2_joint"]][Interfaces::position].get().
    get_value();
  jnt_pos(3) =
    joint_state_interfaces_[joint_id_["gripper_thumb_flexor_3_joint"]][Interfaces::position].get().
    get_value();

  KDL::Frame pose;
  pose_solver_->JntToCart(jnt_pos, pose);

  //****** */

  KDL::JntArray jnt_pos2(4);

  jnt_pos2(0) =
    joint_state_interfaces_[joint_id_["gripper_finger_1_rotatory_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos2(1) =
    joint_state_interfaces_[joint_id_["gripper_finger_1_flexor_1_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos2(2) =
    joint_state_interfaces_[joint_id_["gripper_finger_1_flexor_2_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos2(3) =
    joint_state_interfaces_[joint_id_["gripper_finger_1_flexor_3_joint"]][Interfaces::position].get()
    .
    get_value();

  KDL::Frame pose2;
  pose_solver2_->JntToCart(jnt_pos2, pose2);

  /**** */

  KDL::JntArray jnt_pos3(4);

  jnt_pos3(0) =
    joint_state_interfaces_[joint_id_["gripper_finger_2_rotatory_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos3(1) =
    joint_state_interfaces_[joint_id_["gripper_finger_2_flexor_1_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos3(2) =
    joint_state_interfaces_[joint_id_["gripper_finger_2_flexor_2_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos3(3) =
    joint_state_interfaces_[joint_id_["gripper_finger_2_flexor_3_joint"]][Interfaces::position].get()
    .
    get_value();

  KDL::Frame pose3;

  pose_solver3_->JntToCart(jnt_pos3, pose3);

  /**** */

  KDL::JntArray jnt_pos4(4);

  jnt_pos4(0) =
    joint_state_interfaces_[joint_id_["gripper_finger_3_rotatory_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos4(1) =
    joint_state_interfaces_[joint_id_["gripper_finger_3_flexor_1_joint"]][Interfaces::position].get()
    .
    get_value();

  jnt_pos4(2) =
    joint_state_interfaces_[joint_id_["gripper_finger_3_flexor_2_joint"]][Interfaces::position].get()
    .
    get_value();
  jnt_pos4(3) =
    joint_state_interfaces_[joint_id_["gripper_finger_3_flexor_3_joint"]][Interfaces::position].get()
    .
    get_value();

  KDL::Frame pose4;

  pose_solver4_->JntToCart(jnt_pos4, pose4);


  RCLCPP_ERROR(
    this->get_node()->get_logger(), "Thumb : %f %f %f",
    pose.p.x(), pose.p.y(), pose.p.z());

  RCLCPP_ERROR(
    this->get_node()->get_logger(), "Finger 1: %f %f %f",
    pose2.p.x(), pose2.p.y(), pose2.p.z());

  RCLCPP_ERROR(
    this->get_node()->get_logger(), "Finger 2: %f %f %f",
    pose3.p.x(), pose3.p.y(), pose3.p.z());

  RCLCPP_ERROR(
    this->get_node()->get_logger(), "Finger 3: %f %f %f",
    pose4.p.x(), pose4.p.y(), pose4.p.z());

  for (const auto & joint : params_.joints) {
    current_position_[joint_id_[joint]] =
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_value();
  }
  double * x_, * y_, * z_;
  x_ = new double[4];
  y_ = new double[4];
  z_ = new double[4];

  param_listener_->get_params();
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
  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 1: x: %f, y: %f, z: %f", x_[0], y_[0], z_[0]);

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 2: x: %f, y: %f, z: %f", x_[1], y_[1], z_[1]);

  RCLCPP_INFO(this->get_node()->get_logger(), "Finger 3: x: %f, y: %f, z: %f", x_[2], y_[2], z_[2]);

  RCLCPP_INFO(this->get_node()->get_logger(), "Finger 4: x: %f, y: %f, z: %f", x_[3], y_[3], z_[3]);

  double set_xyz_0[3] = {0.075367, -0.033178, 0.095485};
  double set_xyz_1[3] = {x_[1], y_[1], z_[1]};
  double set_xyz_2[3] = {x_[2], y_[2], z_[2]};
  double set_xyz_3[3] = {x_[3], y_[3], z_[3]};
  bhand_->MoveFingerTip(set_xyz_0, set_xyz_1, set_xyz_2, set_xyz_3);


  bhand_->UpdateControl(frame * ALLEGRO_CONTROL_TIME_INTERVAL);
  bhand_->GetJointTorque(desired_torque_.data());

  for (const auto & joint : params_.joints) {
    command_interfaces_[joint_id_[joint]].set_value(desired_torque_[joint_id_[joint]]);
    /* RCLCPP_INFO(
       this->get_node()->get_logger(), "Joint %s torque: %f", joint.c_str(),
       desired_torque_[joint_id_[joint]]);*/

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
