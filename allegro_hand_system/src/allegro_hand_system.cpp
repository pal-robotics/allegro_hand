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

#include "allegro_hand_system/allegro_hand_system.hpp"

#include <memory>
#include <vector>

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"

namespace allegro_hand_system
{

AllegroHandSystem::AllegroHandSystem()
: driver_(nullptr)
{
}

AllegroHandSystem::~AllegroHandSystem()
{
}

std::vector<hardware_interface::StateInterface> AllegroHandSystem::export_state_interfaces()
{
  /// @todo
  return {};
}

std::vector<hardware_interface::CommandInterface> AllegroHandSystem::export_command_interfaces()
{
  /// @todo
  return {};
}

hardware_interface::return_type AllegroHandSystem::read(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  /// @todo
  return hardware_interface::return_type::ERROR;
}

hardware_interface::return_type AllegroHandSystem::write(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  /// @todo
  return hardware_interface::return_type::ERROR;
}

}  // namespace allegro_hand_system

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_system::AllegroHandSystem,
  hardware_interface::SystemInterface)
