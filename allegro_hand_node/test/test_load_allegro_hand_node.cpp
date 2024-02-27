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

#include <memory>

#include "gtest/gtest.h"

#include "rclcpp/node_options.hpp"
#include "rclcpp/utilities.hpp"

#include "rclcpp_components/component_manager.hpp"

TEST(TestLoadAllegroHandNode, test_load_allegro_hand_node)
{
  rclcpp::init(0, nullptr);

  auto manager = rclcpp_components::ComponentManager();

  auto resources = manager.get_component_resources("allegro_hand_node");

  // only one component in this package
  ASSERT_EQ(resources.size(), 1u);

  auto factory = manager.create_component_factory(resources[0]);

  auto options = rclcpp::NodeOptions();
  ASSERT_NO_THROW(factory->create_node_instance(options));

  rclcpp::shutdown();
}
