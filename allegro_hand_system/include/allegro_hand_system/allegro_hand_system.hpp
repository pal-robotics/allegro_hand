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

#ifndef ALLEGRO_HAND_SYSTEM__ALLEGRO_HAND_SYSTEM_HPP_
#define ALLEGRO_HAND_SYSTEM__ALLEGRO_HAND_SYSTEM_HPP_

#include <memory>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"

// forward declaration
namespace allegro_hand_driver
{
class AllegroHandDriver;
}  // namespace allegro_hand_driver

namespace allegro_hand_system
{

class AllegroHandSystem : public hardware_interface::SystemInterface
{
public:
  AllegroHandSystem();
  virtual ~AllegroHandSystem();

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  std::unique_ptr<allegro_hand_driver::AllegroHandDriver> driver_;
};

}  // namespace allegro_hand_system

#endif  // ALLEGRO_HAND_SYSTEM__ALLEGRO_HAND_SYSTEM_HPP_
