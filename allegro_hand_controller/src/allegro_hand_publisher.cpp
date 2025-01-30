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


class AllegroHandPublisher : public rclcpp::Node
{
public:
  AllegroHandPublisher()
  : Node("allegro_hand_publisher")
  {
    publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
      "allegro_left_hand/joint_cmd",
      10);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&AllegroHandPublisher::publishJointStates, this));
  }

private:
  void publishJointStates()
  {
    auto message = sensor_msgs::msg::JointState();
    message.header.stamp = this->get_clock()->now();

    // Define joint names
    message.name = {
      "gripper_left_thumb_rotatory_joint", "gripper_left_thumb_flexor_1_joint",
      "gripper_left_thumb_flexor_2_joint", "gripper_left_thumb_flexor_3_joint",
      "gripper_left_finger_1_rotatory_joint", "gripper_left_finger_1_flexor_1_joint",
      "gripper_left_finger_1_flexor_2_joint", "gripper_left_finger_1_flexor_3_joint",
      "gripper_left_finger_2_rotatory_joint", "gripper_left_finger_2_flexor_1_joint",
      "gripper_left_finger_2_flexor_2_joint", "gripper_left_finger_2_flexor_3_joint",
      "gripper_left_finger_3_rotatory_joint", "gripper_left_finger_3_flexor_1_joint",
      "gripper_left_finger_3_flexor_2_joint", "gripper_left_finger_3_flexor_3_joint"
    };

    // Generate 10 different trajectories
    for (int i = 0; i < 40; ++i) {
      message.position.clear();
      for (size_t j = 0; j < message.name.size(); ++j) {
        double position = 0.0;
        // Example trajectory generation (simple sine wave for demonstration)
        if (j == 0) {
          position = 0.463;
        } else if (j == 1 || j == 2 || j == 3 || j == 4 || j == 8 || j == 12) {
          position = 0.0;
        } else {
          position = 0.0 + i * 0.025;
        }
        message.position.push_back(position);
      }
      publisher_->publish(message);
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
    rclcpp::sleep_for(std::chrono::seconds(3));
  }

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AllegroHandPublisher>());
  rclcpp::shutdown();
  return 0;
}
