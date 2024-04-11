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
#include <iostream>
#include <string>
#include <chrono>

#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "std_msgs/msg/string.hpp"
#include "play_motion2_msgs/srv/is_motion_ready.hpp"
#include "play_motion2_msgs/action/play_motion2.hpp"
#include "rclcpp_action/create_client.hpp"


using namespace std::chrono_literals;
using ListParameters = rcl_interfaces::srv::ListParameters;
using IsMotionReady = play_motion2_msgs::srv::IsMotionReady;
using PlayMotion2 = play_motion2_msgs::action::PlayMotion2;
using GoalHandlePM2 = rclcpp_action::ClientGoalHandle<PlayMotion2>::SharedPtr;
using FutureGoalHandlePM2 = std::shared_future<GoalHandlePM2>;


const auto kTimeout = 10s;
const double kMaxAbsError = 0.02;

enum play_motion_state
{
  AVAILABLE,
  BUSY,
};

bool check_topic_exists(const std::string & topic_name)
{
  auto node_2 = rclcpp::Node::make_shared("node");
  auto topics = node_2->get_topic_names_and_types();
  for (const auto & topic : topics) {
    if (topic.first == topic_name) {
      return true;
    }
  }
  return false;
}

void wait_close_hand(
  rclcpp::Node::SharedPtr node,
  rclcpp::Client<IsMotionReady>::SharedPtr client,
  play_motion_state state
)
{
  RCLCPP_INFO_EXPRESSION(
    node->get_logger(), state == play_motion_state::BUSY, "waiting for state BUSY");
  RCLCPP_INFO_EXPRESSION(
    node->get_logger(), state == play_motion_state::AVAILABLE, "waiting for state AVAILABLE");

  auto request = std::make_shared<IsMotionReady::Request>();
  request->motion_key = "close_hand";
  bool timeout = false;
  bool play_motion_state = state;
  auto start_time = node->now();
  do {
    auto future_result = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(
        node, future_result,
        kTimeout) == rclcpp::FutureReturnCode::SUCCESS)
    {
      switch (state) {
        case play_motion_state::AVAILABLE:
          play_motion_state = future_result.get()->is_ready;
          break;
        case play_motion_state::BUSY:
          play_motion_state = !future_result.get()->is_ready;
          break;
      }
    }
    timeout = node->now() - start_time > 10s;
    // sleep to avoid spamming many messages of play_motion2
    std::this_thread::sleep_for(100ms);
  } while (!timeout && !play_motion_state);

  ASSERT_FALSE(timeout) << "Timeout while waiting for play_motion2 state";
}
void check_desired_position(
  const sensor_msgs::msg::JointState & joint_states, std::string joint,
  float expected)
{
  auto position = std::distance(
    joint_states.name.cbegin(),
    std::find(joint_states.name.cbegin(), joint_states.name.cend(), joint));
  ASSERT_NEAR(joint_states.position.at(position), expected, kMaxAbsError);
}

void check_open_position(
  const sensor_msgs::msg::JointState & joint_states)
{
  check_desired_position(joint_states, "gripper_thumb_rotatory_joint", 0.46);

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

  for (const auto & joint : joint_names) {
    check_desired_position(joint_states, joint, 0.0);
  }
}

void check_close_position(
  const sensor_msgs::msg::JointState & joint_states)
{
  std::string joint = "gripper_thumb_rotatory_joint";
  check_desired_position(joint_states, joint, 0.463);
  joint = "gripper_thumb_flexor_1_joint";
  check_desired_position(joint_states, joint, 1);
  joint = "gripper_thumb_flexor_2_joint";
  check_desired_position(joint_states, joint, 1.63);
  joint = "gripper_thumb_flexor_3_joint";
  check_desired_position(joint_states, joint, 1.23);
  for (int i = 1; i < 4; i++) {
    joint = "gripper_finger_" + std::to_string(i) + "_rotatory_joint";
    check_desired_position(joint_states, joint, 0.0);
    joint = "gripper_finger_" + std::to_string(i) + "_flexor_1_joint";
    check_desired_position(joint_states, joint, 1.6);
    joint = "gripper_finger_" + std::to_string(i) + "_flexor_2_joint";
    check_desired_position(joint_states, joint, 1.0);
    joint = "gripper_finger_" + std::to_string(i) + "_flexor_3_joint";
    check_desired_position(joint_states, joint, 0.0);
  }
}

void play_motion_hand(rclcpp::Node::SharedPtr node, std::string motion)
{
  auto play_motion_client = rclcpp_action::create_client<play_motion2_msgs::action::PlayMotion2>(
    node,
    "play_motion2");
  ASSERT_TRUE(play_motion_client->wait_for_action_server(kTimeout)) <<
    "Timeout while waiting for play_motion2 action";
  auto pm2_goal = PlayMotion2::Goal();
  pm2_goal.motion_name = motion;
  pm2_goal.skip_planning = true;
  FutureGoalHandlePM2 goal_handle_future = play_motion_client->async_send_goal(pm2_goal);

  ASSERT_EQ(
    rclcpp::spin_until_future_complete(
      node, goal_handle_future,
      kTimeout), rclcpp::FutureReturnCode::SUCCESS);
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
  auto client = node->create_client<IsMotionReady>(
    "play_motion2/is_motion_ready");
  sensor_msgs::msg::JointState joint_states;
  ASSERT_TRUE(client->wait_for_service(kTimeout));
  ASSERT_TRUE(
    rclcpp::wait_for_message<sensor_msgs::msg::JointState>(
      joint_states,
      node, "/joint_states", kTimeout));
  ASSERT_TRUE(client->wait_for_service(kTimeout));
  wait_close_hand(node, client, play_motion_state::AVAILABLE);

  play_motion_hand(node, "close_hand");
  wait_close_hand(node, client, play_motion_state::BUSY);
  wait_close_hand(node, client, play_motion_state::AVAILABLE);
  rclcpp::wait_for_message<sensor_msgs::msg::JointState>(
    joint_states,
    node, "/joint_states", kTimeout);
  check_close_position(joint_states);

  play_motion_hand(node, "open_hand");
  wait_close_hand(node, client, play_motion_state::BUSY);
  wait_close_hand(node, client, play_motion_state::AVAILABLE);
  rclcpp::wait_for_message<sensor_msgs::msg::JointState>(
    joint_states,
    node, "/joint_states", kTimeout);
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
