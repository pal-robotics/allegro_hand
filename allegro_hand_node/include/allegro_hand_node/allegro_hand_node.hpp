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

#ifndef ALLEGRO_HAND_NODE__ALLEGRO_HAND_NODE_HPP_
#define ALLEGRO_HAND_NODE__ALLEGRO_HAND_NODE_HPP_

#include <atomic>
#include <memory>
#include <thread>

#include "allegro_hand_diagnostics/allegro_hand_diagnostics.hpp"

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "rclcpp/node_options.hpp"

#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "realtime_tools/realtime_publisher.hpp"

#include "sensor_msgs/msg/joint_state.hpp"

// forward declaration
namespace allegro_hand_driver
{
class AllegroHandDriverInterface;
}  // namespace allegro_hand_driver

namespace allegro_hand_node
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using StatesMsg = sensor_msgs::msg::JointState;
using CommandsMsg = sensor_msgs::msg::JointState;

class AllegroHandNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit AllegroHandNode(const rclcpp::NodeOptions & options);
  virtual ~AllegroHandNode();

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

protected:
  void update_commands() noexcept;
  void update_states() noexcept;

  void prepare_states_publisher();
  void prepare_commands_subscriber();

protected:
  std::shared_ptr<allegro_hand_driver::AllegroHandDriverInterface> driver_;

  std::shared_ptr<realtime_tools::RealtimePublisher<StatesMsg>> states_publisher_;
  rclcpp::Subscription<CommandsMsg>::SharedPtr commands_subscription_;

  CommandsMsg::SharedPtr commands_msg_;
  std::mutex commands_msg_mutex_;

  std::thread runner_thread_;
  std::atomic_bool do_run_;

  StatesMsg msg_;
  std::shared_ptr<allegro_hand_diagnostics::AllegroHandDiagnosticsInterface> diagnostics_;
  allegro_hand_diagnostics::Diagnostics diagnostics_data_;
};

}  // namespace allegro_hand_node

#endif  // ALLEGRO_HAND_NODE__ALLEGRO_HAND_NODE_HPP_
