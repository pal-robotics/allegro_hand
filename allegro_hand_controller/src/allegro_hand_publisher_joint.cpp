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

#include <vector>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "allegro_msgs/msg/move_fingertip_cmd.hpp"


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto nh = std::make_shared<rclcpp::Node>("grasp_demo_joint");   //
  nh->declare_parameter("gripper_finger_1_flexor_1_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_1_flexor_2_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_1_flexor_3_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_1_rotatory_joint", std::vector<double>());

  nh->declare_parameter("gripper_finger_2_flexor_1_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_2_flexor_2_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_2_flexor_3_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_2_rotatory_joint", std::vector<double>());

  nh->declare_parameter("gripper_finger_3_flexor_1_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_3_flexor_2_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_3_flexor_3_joint", std::vector<double>());
  nh->declare_parameter("gripper_finger_3_rotatory_joint", std::vector<double>());

  nh->declare_parameter("gripper_thumb_flexor_1_joint", std::vector<double>());
  nh->declare_parameter("gripper_thumb_flexor_2_joint", std::vector<double>());
  nh->declare_parameter("gripper_thumb_flexor_3_joint", std::vector<double>());
  nh->declare_parameter("gripper_thumb_rotatory_joint", std::vector<double>());
  nh->declare_parameter("times_from_start", std::vector<double>());


  // Get parameters
  std::vector<double> times_from_starts_ =
    nh->get_parameter("times_from_start").as_double_array();

  RCLCPP_INFO(nh->get_logger(), "Times from start size %f", times_from_starts_[0]);

  std::vector<double> gripper_finger_1_flexor_1_joint_ = nh->get_parameter(
    "gripper_finger_1_flexor_1_joint").as_double_array();
  std::vector<double> gripper_finger_1_flexor_2_joint_ = nh->get_parameter(
    "gripper_finger_1_flexor_2_joint").as_double_array();
  std::vector<double> gripper_finger_1_flexor_3_joint_ = nh->get_parameter(
    "gripper_finger_1_flexor_3_joint").as_double_array();
  std::vector<double> gripper_finger_1_rotatory_joint_ = nh->get_parameter(
    "gripper_finger_1_rotatory_joint").as_double_array();

  std::vector<double> gripper_finger_2_flexor_1_joint_ = nh->get_parameter(
    "gripper_finger_2_flexor_1_joint").as_double_array();
  std::vector<double> gripper_finger_2_flexor_2_joint_ = nh->get_parameter(
    "gripper_finger_2_flexor_2_joint").as_double_array();
  std::vector<double> gripper_finger_2_flexor_3_joint_ = nh->get_parameter(
    "gripper_finger_2_flexor_3_joint").as_double_array();
  std::vector<double> gripper_finger_2_rotatory_joint_ = nh->get_parameter(
    "gripper_finger_2_rotatory_joint").as_double_array();

  std::vector<double> gripper_finger_3_flexor_1_joint_ = nh->get_parameter(
    "gripper_finger_3_flexor_1_joint").as_double_array();
  std::vector<double> gripper_finger_3_flexor_2_joint_ = nh->get_parameter(
    "gripper_finger_3_flexor_2_joint").as_double_array();
  std::vector<double> gripper_finger_3_flexor_3_joint_ = nh->get_parameter(
    "gripper_finger_3_flexor_3_joint").as_double_array();
  std::vector<double> gripper_finger_3_rotatory_joint_ = nh->get_parameter(
    "gripper_finger_3_rotatory_joint").as_double_array();

  std::vector<double> gripper_thumb_flexor_1_joint_ = nh->get_parameter(
    "gripper_thumb_flexor_1_joint").as_double_array();
  std::vector<double> gripper_thumb_flexor_2_joint_ = nh->get_parameter(
    "gripper_thumb_flexor_2_joint").as_double_array();
  std::vector<double> gripper_thumb_flexor_3_joint_ = nh->get_parameter(
    "gripper_thumb_flexor_3_joint").as_double_array();
  std::vector<double> gripper_thumb_rotatory_joint_ = nh->get_parameter(
    "gripper_thumb_rotatory_joint").as_double_array();


  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;

  publisher_ = nh->create_publisher<sensor_msgs::msg::JointState>(
    "allegroHand/joint_cmd",
    10);
  while (rclcpp::ok()) {

    // Saving positions for joint
    for (auto i = 0u; i < times_from_starts_.size(); ++i) {

      auto msg = sensor_msgs::msg::JointState();

      // Define joint names
      msg.name = {
        "gripper_thumb_rotatory_joint", "gripper_thumb_flexor_1_joint",
        "gripper_thumb_flexor_2_joint", "gripper_thumb_flexor_3_joint",
        "gripper_finger_1_rotatory_joint", "gripper_finger_1_flexor_1_joint",
        "gripper_finger_1_flexor_2_joint", "gripper_finger_1_flexor_3_joint",
        "gripper_finger_2_rotatory_joint", "gripper_finger_2_flexor_1_joint",
        "gripper_finger_2_flexor_2_joint", "gripper_finger_2_flexor_3_joint",
        "gripper_finger_3_rotatory_joint", "gripper_finger_3_flexor_1_joint",
        "gripper_finger_3_flexor_2_joint", "gripper_finger_3_flexor_3_joint"
      };

      msg.position.push_back(gripper_thumb_rotatory_joint_.at(i));
      msg.position.push_back(gripper_thumb_flexor_1_joint_.at(i));
      msg.position.push_back(gripper_thumb_flexor_2_joint_.at(i));
      msg.position.push_back(gripper_thumb_flexor_3_joint_.at(i));

      msg.position.push_back(gripper_finger_1_rotatory_joint_.at(i));
      msg.position.push_back(gripper_finger_1_flexor_1_joint_.at(i));
      msg.position.push_back(gripper_finger_1_flexor_2_joint_.at(i));
      msg.position.push_back(gripper_finger_1_flexor_3_joint_.at(i));

      msg.position.push_back(gripper_finger_2_rotatory_joint_.at(i));
      msg.position.push_back(gripper_finger_2_flexor_1_joint_.at(i));
      msg.position.push_back(gripper_finger_2_flexor_2_joint_.at(i));
      msg.position.push_back(gripper_finger_2_flexor_3_joint_.at(i));

      msg.position.push_back(gripper_finger_3_rotatory_joint_.at(i));
      msg.position.push_back(gripper_finger_3_flexor_1_joint_.at(i));
      msg.position.push_back(gripper_finger_3_flexor_2_joint_.at(i));
      msg.position.push_back(gripper_finger_3_flexor_3_joint_.at(i));

      publisher_->publish(msg);

      rclcpp::sleep_for(
        std::chrono::milliseconds(
          500));
    }
    rclcpp::shutdown();
  }
  return 0;
}
