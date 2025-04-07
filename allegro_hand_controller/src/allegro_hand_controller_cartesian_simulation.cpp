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

#include "allegro_hand_controller/allegro_hand_controller_cartesian_simulation.hpp"
namespace allegro_hand_controller
{
using std::placeholders::_1;


AllegroHandControllerCartesianSimulation::AllegroHandControllerCartesianSimulation()
: controller_interface::ControllerInterface(),
  dt_(0, 0)
{
  state_interface_names_.resize(kTotalDegreesOfFreedom);
  desired_fingertip_.resize(4);
  set_xyz_.resize(4);
  for (int i = 0; i < 4; i++) {
    set_xyz_[i] = new double[3];
  }
}

controller_interface::CallbackReturn AllegroHandControllerCartesianSimulation::on_init()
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
AllegroHandControllerCartesianSimulation::command_interface_configuration()
const
{
  std::vector<std::string> command_interfaces_config_names;

  controller_interface::InterfaceConfiguration conf;
  conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint_name : joint_names_) {
    conf.names.push_back(joint_name + "/position");
  }
  return conf;
}

controller_interface::InterfaceConfiguration
AllegroHandControllerCartesianSimulation::state_interface_configuration()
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

controller_interface::CallbackReturn AllegroHandControllerCartesianSimulation::on_configure(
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

  // This order is necessary to make bhand work
  for (auto finger : finger_name_) {
    if (finger == "finger_1") {
      finger_id_.insert(std::make_pair(finger, 0));
    } else if (finger == "finger_2") {
      finger_id_.insert(std::make_pair(finger, 1));
    } else if (finger == "finger_3") {
      finger_id_.insert(std::make_pair(finger, 2));
    } else if (finger == "thumb_finger") {
      finger_id_.insert(std::make_pair(finger, 3));
    } else {
      RCLCPP_ERROR(
        this->get_node()->get_logger(), "Finger name %s is not valid", finger.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // creating kinematic tree from robot description

  if (tree_.getNrOfJoints() == 0) {
    RCLCPP_DEBUG(this->get_node()->get_logger(), "Reading tree from robot_description...");
    if (!kdl_parser::treeFromString(this->get_robot_description(), tree_)) {
      RCLCPP_ERROR(this->get_node()->get_logger(), "Failed to construct kdl tree!");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  // Creating a chain for each finger to compute the forward kinematics
  chain_.resize(4);
  current_jnt_array_.resize(4);
  desired_jnt_array_.resize(4);
  current_pose_.resize(4);
  desired_pose_.resize(4);
  for (auto finger : finger_name_) {
    if (!tree_.getChain(
        params_.which_hand + "_palm_link",
        params_.which_hand + "_" + finger + "_tip_link",
        chain_[finger_id_[finger]]))
    {
      RCLCPP_ERROR(
        this->get_node()->get_logger(), "Failed to construct kdl chain for finger %s",
        finger.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    current_jnt_array_[finger_id_[finger]].resize(chain_[finger_id_[finger]].getNrOfJoints());
    desired_jnt_array_[finger_id_[finger]].resize(chain_[finger_id_[finger]].getNrOfJoints());
  }

  // Creating a solver for each chain to compute the forward kinematics
  fk_solver_.resize(4);
  ik_pos_solver_.resize(4);
  Eigen::Matrix<double, 6, 1> L;
  L << 1.0, 1.0, 1.0, 0.0, 0.0, 0.0;       // Only position weights are set
  for (auto finger : finger_name_) {
    fk_solver_[finger_id_[finger]] =
      new KDL::ChainFkSolverPos_recursive(chain_[finger_id_[finger]]);
    ik_pos_solver_[finger_id_[finger]] = new KDL::ChainIkSolverPos_LMA(
      chain_[finger_id_[finger]], L);
  }

  // Adding joint limits
  const std::string urdf = get_robot_description();

  urdf::Model model;
  if (!model.initString(urdf)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse URDF");
    return controller_interface::CallbackReturn::ERROR;
  }

  // input_ref_.writeFromNonRT(msg);

  hard_limits.resize(params_.joints.size());

  for (const auto & joint : params_.joints) {
    if (!joint_limits::getJointLimits(model.getJoint(joint), hard_limits[joint_id_[joint]])) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to get hard limits from URDF");
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  dt_ = rclcpp::Duration(std::chrono::duration<double, std::milli>(1e3 / this->get_update_rate()));

  // callback to set desire joint position

  size_t pos = params_.which_hand.rfind('_');
  std::string side;

  if (pos != std::string::npos) {
    side = params_.which_hand.substr(pos);  // Extract "right" or "left"
  } else {
    side = "";
  }
  joint_cmd_sub_ =
    get_node()->create_subscription<allegro_msgs::msg::MoveFingertipCmd>(
    "allegro" + side + "_hand/fingertip_cmd", 1,
    std::bind(&AllegroHandControllerCartesianSimulation::setFingerTipCallback, this, _1));
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type AllegroHandControllerCartesianSimulation::update(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  t_curr_ = t_curr_ + dt_.seconds();

  interpolate(t_curr_);

  for (const auto & joint : params_.joints) {
    position_interpolated_[joint_id_[joint]] = std::clamp(
      position_interpolated_[joint_id_[joint]], hard_limits[joint_id_[joint]].min_position + eps_,
      hard_limits[joint_id_[joint]].max_position - eps_);
  }

  for (auto finger : finger_name_) {
    for (size_t i = 0; i < chain_[finger_id_[finger]].getNrOfJoints(); i++) {
      current_jnt_array_[finger_id_[finger]](i) =
        current_position_[joint_id_[chain_[finger_id_[finger]].getSegment(i).getJoint().getName()]
        ];
    }
  }

  for (auto finger : finger_name_) {
    ik_pos_solver_[finger_id_[finger]]->CartToJnt(
      current_jnt_array_[finger_id_[finger]],
      desired_pose_[finger_id_[finger]],
      desired_jnt_array_[finger_id_[finger]]);
  }

  params_ = param_listener_->get_params();
  Array Kp;
  Array Kd;
  for (const auto & joint : params_.joints) {
    const auto & gains = params_.gains.joints_map.at(joint);

    Kp[joint_id_[joint]] = gains.p;
    Kd[joint_id_[joint]] = gains.d;
  }

  for (auto joint : params_.joints) {
    if (!command_interfaces_[joint_id_[joint]].set_value(position_interpolated_[joint_id_[joint]]))
    {
      RCLCPP_ERROR(
        this->get_node()->get_logger(), "Failed to set command value for joint %s",
        joint.c_str());
      return controller_interface::return_type::ERROR;
    }
  }

  frame++;

  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn AllegroHandControllerCartesianSimulation::on_activate(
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
  }

  // Retrieving joint array for each finger
  for (auto finger : finger_name_) {
    for (size_t i = 0; i < chain_[finger_id_[finger]].getNrOfJoints(); i++) {
      current_jnt_array_[finger_id_[finger]](i) =
        current_position_[joint_id_[chain_[finger_id_[finger]].getSegment(i).getJoint().getName()]
        ];
    }
  }

  // Obtaining initial pose for each finger
  for (auto finger : finger_name_) {
    fk_solver_[finger_id_[finger]]->JntToCart(
      current_jnt_array_[finger_id_[finger]],
      current_pose_[finger_id_[finger]]);
  }

  // printing current pose for each finger

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Current pose for each finger: ");

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 1: x: %f, y: %f, z: %f",
    current_pose_[finger_id_["finger_1"]].p.x(),
    current_pose_[finger_id_["finger_1"]].p.y(),
    current_pose_[finger_id_["finger_1"]].p.z());

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 2: x: %f, y: %f, z: %f",
    current_pose_[finger_id_["finger_2"]].p.x(),
    current_pose_[finger_id_["finger_2"]].p.y(),
    current_pose_[finger_id_["finger_2"]].p.z());

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Finger 3: x: %f, y: %f, z: %f",
    current_pose_[finger_id_["finger_3"]].p.x(),
    current_pose_[finger_id_["finger_3"]].p.y(),
    current_pose_[finger_id_["finger_3"]].p.z());

  RCLCPP_INFO(
    this->get_node()->get_logger(), "Thumb: x: %f, y: %f, z: %f",
    current_pose_[finger_id_["thumb_finger"]].p.x(),
    current_pose_[finger_id_["thumb_finger"]].p.y(),
    current_pose_[finger_id_["thumb_finger"]].p.z());

  for (auto finger : finger_name_) {
    desired_fingertip_[finger_id_[finger]][axes::x] = current_pose_[finger_id_[finger]].p.x();
    desired_fingertip_[finger_id_[finger]][axes::y] = current_pose_[finger_id_[finger]].p.y();
    desired_fingertip_[finger_id_[finger]][axes::z] = current_pose_[finger_id_[finger]].p.z();
  }

  position_start_ = current_position_;
  desired_position_ = current_position_;

  rt_buffer_ptr_ = realtime_tools::RealtimeBuffer<std::shared_ptr<sensor_msgs::msg::JointState>>(
    nullptr);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn AllegroHandControllerCartesianSimulation::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  release_interfaces();
  for (auto joint : params_.joints) {
    joint_state_interfaces_[joint_id_[joint]].clear();
  }

  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    if (!command_interfaces_[i].set_value(0.0)) {  // Set effort to 0 to deactivate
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

// Called when a desired fingertip position message is received
void AllegroHandControllerCartesianSimulation::setFingerTipCallback(
  allegro_msgs::msg::MoveFingertipCmd::ConstSharedPtr msg)
{
  desired_fingertip_[finger_id_["thumb_finger"]][axes::x] =
    msg->gripper_thumb_finger_tip_link.data[0];
  desired_fingertip_[finger_id_["thumb_finger"]][axes::y] =
    msg->gripper_thumb_finger_tip_link.data[1];
  desired_fingertip_[finger_id_["thumb_finger"]][axes::z] =
    msg->gripper_thumb_finger_tip_link.data[2];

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
      joint_state_interfaces_[joint_id_[joint]][Interfaces::position].get().get_optional().value();
  }

  // Retrieving joint array for each finger
  for (auto finger : finger_name_) {
    for (size_t i = 0; i < chain_[finger_id_[finger]].getNrOfJoints(); i++) {
      current_jnt_array_[finger_id_[finger]](i) =
        current_position_[joint_id_[chain_[finger_id_[finger]].getSegment(i).getJoint().getName()]
        ];
    }
  }

  // Obtaining initial pose for each finger
  for (auto finger : finger_name_) {
    fk_solver_[finger_id_[finger]]->JntToCart(
      current_jnt_array_[finger_id_[finger]],
      current_pose_[finger_id_[finger]]);
  }

  for (auto finger : finger_name_) {
    desired_pose_[finger_id_[finger]].p = KDL::Vector(
      desired_fingertip_[finger_id_[finger]][axes::x],
      desired_fingertip_[finger_id_[finger]][axes::y],
      desired_fingertip_[finger_id_[finger]][axes::z]);
    RCLCPP_INFO(
      this->get_node()->get_logger(),
      "Desired pose for each finger: desired pose for %s: x: %f, y: %f, z: %f",
      finger.c_str(), desired_pose_[finger_id_[finger]].p.x(),
      desired_pose_[finger_id_[finger]].p.y(),
      desired_pose_[finger_id_[finger]].p.z());
  }

  for (auto finger : finger_name_) {
    ik_pos_solver_[finger_id_[finger]]->CartToJnt(
      current_jnt_array_[finger_id_[finger]],
      desired_pose_[finger_id_[finger]],
      desired_jnt_array_[finger_id_[finger]]);
  }

  position_start_ = current_position_;

  for (auto finger : finger_name_) {
    for (size_t i = 0; i < chain_[finger_id_[finger]].getNrOfJoints(); i++) {
      desired_position_[joint_id_[chain_[finger_id_[finger]].getSegment(i).getJoint().getName()]]
        =
        desired_jnt_array_[finger_id_[finger]](i);
    }
  }

  compute_trajectory_params();

  t_curr_ = 0.0;
}

void AllegroHandControllerCartesianSimulation::compute_trajectory_params()
{
  t_acc_ = 0.0;
  t_flat_ = 0.0;
  a_max_ = 0.0;

  // Computing timing parameters of position trajectory
  if (desired_position_ != position_start_) {
    int maxDiffIndex = 0;
    double maxDiff = std::abs(desired_position_[0] - position_start_[0]);

    for (size_t i = 1; i < position_start_.size(); ++i) {
      double currentDiff = std::abs(desired_position_[i] - position_start_[i]);
      if (currentDiff > maxDiff) {
        maxDiff = currentDiff;
        maxDiffIndex = i;
      }
    }


    a_max_ = v_max / ( 2 * dt_.seconds());
    t_acc_ = v_max / a_max_;
    t_flat_ =
      (std::abs(desired_position_[maxDiffIndex] - position_start_[maxDiffIndex]) - v_max *
      t_acc_) /
      v_max;

    scale_traj_ = std::abs(desired_position_[maxDiffIndex] - position_start_[maxDiffIndex]);
  }
}


void AllegroHandControllerCartesianSimulation::interpolate(double t_curr)
{
  // Check if the trajectory is already reached
  if (desired_position_ == position_start_) {
    position_interpolated_ = desired_position_;
    return;
  }

  double s = 0;

  // Computing the trajectory based on the current interpolation time
  for (auto joint : params_.joints) {
    if (t_curr < t_acc_) {
      s = 0.5 * a_max_ * t_curr * t_curr;
    } else if (t_curr >= t_acc_ && t_curr < t_acc_ + t_flat_) {
      s = v_max *
        (std::abs(desired_position_[joint_id_[joint]] - position_start_[joint_id_[joint]])) /
        scale_traj_ *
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
  allegro_hand_controller::AllegroHandControllerCartesianSimulation,
  controller_interface::ControllerInterface)
