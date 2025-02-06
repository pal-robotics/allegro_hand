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
#include <string>
#include <vector>

#include "allegro_hand_diagnostics/allegro_hand_diagnostics.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/duration.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/time.hpp"

#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

// forward declaration
namespace allegro_hand_driver
{
class AllegroHandDriverInterface;
}  // namespace allegro_hand_driver

namespace allegro_hand_system
{

class AllegroHandSystem : public hardware_interface::SystemInterface
{
public:
  AllegroHandSystem();
  virtual ~AllegroHandSystem();

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

protected:
  rclcpp::Node::SharedPtr node_;

  std::shared_ptr<allegro_hand_driver::AllegroHandDriverInterface> driver_;

  std::string can_device_;
  std::string side_;
  std::string joint_prefix_;

  double velocity_placeholder_;
  double effort_placeholder_;
  std::shared_ptr<allegro_hand_diagnostics::AllegroHandDiagnosticsInterface> diagnostics_;
  allegro_hand_diagnostics::Diagnostics diagnostics_data_;
  std::string statistics_topic_;
  std::string node_name_;

  std::atomic_bool do_run_;
  std::thread runner_thread_;
};

}  // namespace allegro_hand_system

#endif  // ALLEGRO_HAND_SYSTEM__ALLEGRO_HAND_SYSTEM_HPP_
