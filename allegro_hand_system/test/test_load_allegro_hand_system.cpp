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

#include "gtest/gtest.h"

#include "hardware_interface/system_interface.hpp"

#include "pluginlib/class_loader.hpp"

#include "rclcpp/utilities.hpp"

TEST(TestLoadAllegroHandSystem, test_load_allegro_hand_system)
{
  rclcpp::init(0, nullptr);

  std::shared_ptr<pluginlib::ClassLoader<hardware_interface::SystemInterface>> loader =
    std::make_shared<pluginlib::ClassLoader<hardware_interface::SystemInterface>>(
    "hardware_interface",
    "hardware_interface::SystemInterface");

  ASSERT_NO_THROW(loader->createSharedInstance("allegro_hand_system/AllegroHandSystem"));

  rclcpp::shutdown();
}
