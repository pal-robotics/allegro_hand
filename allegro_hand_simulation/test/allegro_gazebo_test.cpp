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
#include "rclcpp/wait_for_message.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"

#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using ListControllers = controller_manager_msgs::srv::ListControllers;


const auto TIMEOUT = 10s;
const auto PLAY_MOTION_STATE_TIMEOUT = 30s;
constexpr double MAX_ABS_ERROR = 0.02;

bool checkTopicExists(const std::string & topic_name)
{
  auto node = rclcpp::Node::make_shared("allegro_test_node");
  auto topics = node->get_topic_names_and_types();
  for (const auto & topic : topics) {
    if (topic.first == topic_name) {
      return true;
    }
  }
  return false;
}
TEST(AllegroTest, AllegroTest)
{
  const auto node = rclcpp::Node::make_shared("allegro_test_node");

  ASSERT_TRUE(true);
  auto client = node->create_client<ListControllers>(
    "controller_manager/list_controllers");
  ASSERT_TRUE(client->wait_for_service(TIMEOUT));

  std::string topic_name = "/joint_states";
  ASSERT_TRUE(checkTopicExists(topic_name));
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest();
  const auto ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
