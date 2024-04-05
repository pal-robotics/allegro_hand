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

#include <gtest/gtest.h>

#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using namespace std::chrono_literals;
using ListParameters = rcl_interfaces::srv::ListParameters;

const auto kTimeout = 10s;
const double kMaxAbsError = 0.02;

bool check_topic_exists(const std::string & topic_name)
{
  auto node_2 = rclcpp::Node::make_shared("node");
  auto topics = node_2->get_topic_names_and_types();
  for (const auto & topic : topics) {
    if (topic.first == topic_name) {
      std::cout << topic.first;
      return true;
    }
  }
  return false;
}

void open_hand() {}
void close_hand(rclcpp::Node::SharedPtr node, sensor_msgs::msg::JointState & joint_states)
{
  auto publisher_ =
    node->create_publisher<trajectory_msgs::msg::JointTrajectory>("joint_trajectory", 10);
  auto timer_ = node->create_wall_timer(
    1s, [publisher_, node]() {
      auto msg = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
      msg->header.stamp = node->now();
      msg->joint_names = {"gripper_thumb_rotatory_joint", "gripper_thumb_flexor_1_joint",
        "gripper_thumb_flexor_2_joint", "gripper_thumb_flexor_3_joint",
        "gripper_finger_1_rotatory_joint", "gripper_finger_1_flexor_1_joint",
        "gripper_finger_1_flexor_2_joint", "gripper_finger_1_flexor_3_joint",
        "gripper_finger_2_rotatory_joint", "gripper_finger_2_flexor_1_joint",
        "gripper_finger_2_flexor_2_joint", "gripper_finger_2_flexor_3_joint",
        "gripper_finger_3_rotatory_joint", "gripper_finger_3_flexor_1_joint",
        "gripper_finger_3_flexor_2_joint", "gripper_finger_3_flexor_3_joint"};

      auto point = std::make_shared<trajectory_msgs::msg::JointTrajectoryPoint>();
      point->positions = {0.7};
      // point->velocities = {0.0, 0.0, 0.0};
      // point->accelerations = {0.0, 0.0, 0.0};

      point->time_from_start = rclcpp::Duration(1, 0);

      msg->points.push_back(*point);

      publisher_->publish(*msg);
      RCLCPP_INFO(node->get_logger(), "Published joint trajectory message");
    });
}

void check_open_position(
  const sensor_msgs::msg::JointState & joint_states)
{
  auto position =
    std::distance(
    joint_states.name.cbegin(),
    std::find(
      joint_states.name.cbegin(), joint_states.name.cend(),
      "gripper_thumb_rotatory_joint"));
  ASSERT_NEAR(joint_states.position.at(position), 0.463, kMaxAbsError);
  auto joint_names = {"gripper_thumb_flexor_1_joint",
    "gripper_thumb_flexor_2_joint", "gripper_thumb_flexor_3_joint",
    "gripper_finger_1_rotatory_joint", "gripper_finger_1_flexor_1_joint",
    "gripper_finger_1_flexor_2_joint", "gripper_finger_1_flexor_3_joint",
    "gripper_finger_2_rotatory_joint", "gripper_finger_2_flexor_1_joint",
    "gripper_finger_2_flexor_2_joint", "gripper_finger_2_flexor_3_joint",
    "gripper_finger_3_rotatory_joint", "gripper_finger_3_flexor_1_joint",
    "gripper_finger_3_flexor_2_joint", "gripper_finger_3_flexor_3_joint"};

  auto point = trajectory_msgs::msg::JointTrajectoryPoint();
  point.positions.resize(joint_states.position.size());
  for (size_t i = 0; i < joint_states.position.size(); ++i) {
    point.positions[i] = joint_states.position[i];
    // point.velocities.push_back(0.0); // Assuming zero velocity for now
    // point.accelerations.push_back(0.0); // Assuming zero acceleration for now
  }
  point.time_from_start = rclcpp::Duration(1, 0);
  // msg->points.push_back(point);

  // publisher->publish(*msg);
}

void check_close_position(
  const sensor_msgs::msg::JointState & joint_states)
{
  auto position =
    std::distance(
    joint_states.name.cbegin(),
    std::find(
      joint_states.name.cbegin(), joint_states.name.cend(),
      "gripper_thumb_rotatory_joint"));
  ASSERT_NEAR(joint_states.position.at(position), 0.463, kMaxAbsError);
  auto joint_names = {"gripper_thumb_flexor_1_joint",
    "gripper_thumb_flexor_2_joint", "gripper_thumb_flexor_3_joint",
    "gripper_finger_1_rotatory_joint", "gripper_finger_1_flexor_1_joint",
    "gripper_finger_1_flexor_2_joint", "gripper_finger_1_flexor_3_joint",
    "gripper_finger_2_rotatory_joint", "gripper_finger_2_flexor_1_joint",
    "gripper_finger_2_flexor_2_joint", "gripper_finger_2_flexor_3_joint",
    "gripper_finger_3_rotatory_joint", "gripper_finger_3_flexor_1_joint",
    "gripper_finger_3_flexor_2_joint", "gripper_finger_3_flexor_3_joint"};
  // for (const auto & joint : joint_names) {
  //   auto positions =
  //     std::distance(
  //     joint_states.name.cbegin(),
  //     std::find(
  //       joint_states.name.cbegin(), joint_states.name.cend(), joint));
  //   ASSERT_NEAR(joint_states.position.at(positions), 0.0, kMaxAbsError);
  // }
}


TEST(AllegroTest, CheckFirstPosition)
{
  const auto node = rclcpp::Node::make_shared("allegro_test_node");
  auto client = node->create_client<ListParameters>(
    "/gazebo/list_parameters");

  // wait until gazebo is ready
  ASSERT_TRUE(client->wait_for_service(kTimeout));

  std::string topic_name = "/joint_states";
  ASSERT_TRUE(check_topic_exists(topic_name));
  sensor_msgs::msg::JointState joint_states;
  ASSERT_TRUE(
    rclcpp::wait_for_message<sensor_msgs::msg::JointState>(
      joint_states,
      node, "/joint_states", kTimeout));
  check_open_position(joint_states);
}

TEST(AllegroTest, CheckMotions)
{
  const auto node = rclcpp::Node::make_shared("allegro_test_motions");
  auto client = node->create_client<ListParameters>(
    "/gazebo/list_parameters");
  ASSERT_TRUE(client->wait_for_service(kTimeout));

  sensor_msgs::msg::JointState joint_states;
  ASSERT_TRUE(
    rclcpp::wait_for_message<sensor_msgs::msg::JointState>(
      joint_states,
      node, "/joint_states", kTimeout));
  std::cout << joint_states.position[0];
  close_hand(node, joint_states);
  check_close_position(joint_states); //TODO
  open_hand();  //TODO
  check_open_position(joint_states);
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest();
  const auto ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
