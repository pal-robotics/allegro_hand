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


class AllegroHandPublisher : public rclcpp::Node
{
public:
  AllegroHandPublisher(
    std::vector<std::string> fingertip, std::vector<double> waypoints,
    std::vector<double> times_from_start)
  : Node("allegro_hand_publisher"),
    fingertip_names_(fingertip),
    waypoints_(waypoints),
    times_from_starts_(times_from_start)
  {
    publisher_ = this->create_publisher<allegro_msgs::msg::MoveFingertipCmd>(
      "allegroHand/fingertip_cmd",
      10);


    timer_ = this->create_wall_timer(
      std::chrono::seconds(1000),
      std::bind(&AllegroHandPublisher::publishJointStates, this));


  }

private:
  void publishJointStates()
  {

    int idx = 0;

    int vector_pos = idx;
    // Saving positions for joint
    for (auto i = 0u; i < times_from_starts_.size(); ++i) {

      allegro_msgs::msg::MoveFingertipCmd msg;

      msg.gripper_finger_1_tip_link.data.push_back(waypoints_.at(vector_pos));
      msg.gripper_finger_1_tip_link.data.push_back(waypoints_.at(vector_pos + 1));
      msg.gripper_finger_1_tip_link.data.push_back(waypoints_.at(vector_pos + 2));
      msg.gripper_finger_2_tip_link.data.push_back(waypoints_.at(vector_pos + 3));
      msg.gripper_finger_2_tip_link.data.push_back(waypoints_.at(vector_pos + 4));
      msg.gripper_finger_2_tip_link.data.push_back(waypoints_.at(vector_pos + 5));
      msg.gripper_finger_3_tip_link.data.push_back(waypoints_.at(vector_pos + 6));
      msg.gripper_finger_3_tip_link.data.push_back(waypoints_.at(vector_pos + 7));
      msg.gripper_finger_3_tip_link.data.push_back(waypoints_.at(vector_pos + 8));
      msg.gripper_thumb_finger_tip_link.data.push_back(waypoints_.at(vector_pos + 9));
      msg.gripper_thumb_finger_tip_link.data.push_back(waypoints_.at(vector_pos + 10));
      msg.gripper_thumb_finger_tip_link.data.push_back(waypoints_.at(vector_pos + 11));

      publisher_->publish(msg);


      double t = times_from_starts_.at(i + 1) -
        times_from_starts_.at(i);

      vector_pos += 12;
      rclcpp::sleep_for(
        std::chrono::seconds(
          5));
    }


    rclcpp::sleep_for(std::chrono::seconds(3));


  }
  rclcpp::Publisher<allegro_msgs::msg::MoveFingertipCmd>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<double> waypoints_;

  std::vector<double> times_from_starts_;
  std::vector<std::string> fingertip_names_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto nh = std::make_shared<rclcpp::Node>("grasp_demo");
  nh->declare_parameter("fingertip_names", std::vector<std::string>());
  nh->declare_parameter("waypoints", std::vector<double>());
  nh->declare_parameter("times_from_start", std::vector<double>());

  // Get parameters
  std::vector<std::string> fingertip_names_ =
    nh->get_parameter("fingertip_names").as_string_array();
  std::vector<double> waypoints_ = nh->get_parameter("waypoints").as_double_array();
  std::vector<double> times_from_starts_ = nh->get_parameter("times_from_start").as_double_array();

  rclcpp::Publisher<allegro_msgs::msg::MoveFingertipCmd>::SharedPtr publisher_;

  publisher_ = nh->create_publisher<allegro_msgs::msg::MoveFingertipCmd>(
    "allegroHand/fingertip_cmd",
    10);
  while (rclcpp::ok()) {
    int idx = 0;

    int vector_pos = idx;
    // Saving positions for joint
    for (auto i = 0u; i < times_from_starts_.size(); ++i) {

      allegro_msgs::msg::MoveFingertipCmd msg;

      msg.gripper_finger_1_tip_link.data.push_back(waypoints_.at(vector_pos));
      msg.gripper_finger_1_tip_link.data.push_back(waypoints_.at(vector_pos + 1));
      msg.gripper_finger_1_tip_link.data.push_back(waypoints_.at(vector_pos + 2));
      msg.gripper_finger_2_tip_link.data.push_back(waypoints_.at(vector_pos + 3));
      msg.gripper_finger_2_tip_link.data.push_back(waypoints_.at(vector_pos + 4));
      msg.gripper_finger_2_tip_link.data.push_back(waypoints_.at(vector_pos + 5));
      msg.gripper_finger_3_tip_link.data.push_back(waypoints_.at(vector_pos + 6));
      msg.gripper_finger_3_tip_link.data.push_back(waypoints_.at(vector_pos + 7));
      msg.gripper_finger_3_tip_link.data.push_back(waypoints_.at(vector_pos + 8));
      msg.gripper_thumb_finger_tip_link.data.push_back(waypoints_.at(vector_pos + 9));
      msg.gripper_thumb_finger_tip_link.data.push_back(waypoints_.at(vector_pos + 10));
      msg.gripper_thumb_finger_tip_link.data.push_back(waypoints_.at(vector_pos + 11));

      publisher_->publish(msg);

      vector_pos += 12;
      rclcpp::sleep_for(
        std::chrono::milliseconds(
          100));
    }

    rclcpp::shutdown();

  }
  return 0;
}
