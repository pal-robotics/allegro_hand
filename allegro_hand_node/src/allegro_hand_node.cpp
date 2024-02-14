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

#include "allegro_hand_node/allegro_hand_node.hpp"

#include <memory>

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "rclcpp_components/register_node_macro.hpp"

namespace allegro_hand_node
{

AllegroHandNode::AllegroHandNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("allegro_hand_node", options),
  driver_(nullptr)
{
}

AllegroHandNode::~AllegroHandNode()
{
}

CallbackReturn AllegroHandNode::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = std::make_shared<rclcpp::Logger>(get_logger().get_child("driver"));
  driver_ = std::make_unique<allegro_hand_driver::AllegroHandDriver>(logger);

  /// @todo
  return CallbackReturn::FAILURE;
}

}  // namespace allegro_hand_node

RCLCPP_COMPONENTS_REGISTER_NODE(allegro_hand_node::AllegroHandNode)
