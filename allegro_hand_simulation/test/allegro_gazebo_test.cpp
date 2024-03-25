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

using namespace std::chrono_literals;
using ListParameters = rcl_interfaces::srv::ListParameters;

const auto kTimeout = 10s;
const double kMaxAbsError = 0.02;

bool check_topic_exists(const std::string & topic_name)
{
  auto node = rclcpp::Node::make_shared("allegro_topic_test_node");
  auto topics = node->get_topic_names_and_types();
  for (const auto & topic : topics) {
    if (topic.first == topic_name) {
      return true;
    }
  }
  return false;
}

void check_first_joint_position(
  const sensor_msgs::msg::JointState & joint_states)
{
  auto position =
    std::distance(
    joint_states.name.cbegin(),
    std::find(
      joint_states.name.cbegin(), joint_states.name.cend(),
      "gripper_thumb_rotatory_joint"));
  ASSERT_NEAR(joint_states.position.at(position), 0.463, kMaxAbsError);
  std::cout << " \n ESTADOOO" << joint_states.position.at(position);
  auto joint_names = {"gripper_thumb_flexor_1_joint",
    "gripper_thumb_flexor_2_joint", "gripper_thumb_flexor_3_joint",
    "gripper_finger_1_rotatory_joint", "gripper_finger_1_flexor_1_joint",
    "gripper_finger_1_flexor_2_joint", "gripper_finger_1_flexor_3_joint",
    "gripper_finger_2_rotatory_joint", "gripper_finger_2_flexor_1_joint",
    "gripper_finger_2_flexor_2_joint", "gripper_finger_2_flexor_3_joint",
    "gripper_finger_3_rotatory_joint", "gripper_finger_3_flexor_1_joint",
    "gripper_finger_3_flexor_2_joint", "gripper_finger_3_flexor_3_joint"};
  for (const auto & joint : joint_names) {
    auto positions =
      std::distance(
      joint_states.name.cbegin(),
      std::find(
        joint_states.name.cbegin(), joint_states.name.cend(), joint));
    ASSERT_NEAR(joint_states.position.at(positions), 0.0, kMaxAbsError);
    std::cout << " \n ESTADOOO" << joint_states.position.at(positions);
  }
}

TEST(AllegroTest, AllegroTest)
{
  const auto node = rclcpp::Node::make_shared("allegro_test_node");
  auto client = node->create_client<ListParameters>(
    "/gazebo/list_parameters");
  ASSERT_TRUE(client->wait_for_service(kTimeout));

  std::string topic_name = "/joint_states";
  ASSERT_TRUE(check_topic_exists(topic_name));
  if (check_topic_exists(topic_name)) {
    sensor_msgs::msg::JointState joint_states;
    rclcpp::wait_for_message<sensor_msgs::msg::JointState>(
      joint_states,
      node, "/joint_states");
    check_first_joint_position(joint_states);
  }
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest();
  const auto ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
