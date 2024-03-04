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

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"

#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace allegro_hand_system
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

constexpr auto kNaN = std::numeric_limits<double>::quiet_NaN();

constexpr auto kCanDeviceName = "can_device";
constexpr auto kCanDevice = "can0";

static const std::vector<std::string> kFingerNames = {"index", "middle", "pinky", "thumb"};

AllegroHandSystem::AllegroHandSystem()
: node_(nullptr),
  driver_(nullptr),
  can_device_(kCanDevice)
{
}

AllegroHandSystem::~AllegroHandSystem()
{
}

CallbackReturn AllegroHandSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  node_ = std::make_shared<rclcpp::Node>(info.name);

  const auto can_device = info.hardware_parameters.find(kCanDeviceName);
  if (can_device != info.hardware_parameters.end()) {
    can_device_ = can_device->second;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  /// @note this allows for mock injection when testing
  if (!driver_) {
    auto logger = std::make_shared<rclcpp::Logger>(node_->get_logger().get_child("driver"));
    driver_ = std::make_shared<allegro_hand_driver::AllegroHandDriver>(logger);
  }

  driver_->set_can_interface_name(can_device_);

  if (!driver_->configure()) {
    return CallbackReturn::FAILURE;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  driver_->cleanup();
  driver_.reset();

  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> AllegroHandSystem::export_state_interfaces()
{
  const auto & hand_states = driver_->hand_position_states();
  std::vector<hardware_interface::StateInterface> states;

  for (auto finger_idx = 0u; finger_idx < allegro_hand_driver::kNumFingers; ++finger_idx) {
    for (auto joint_idx = 0u; joint_idx < allegro_hand_driver::kNumJoints; ++joint_idx) {
      const auto joint_name = kFingerNames[finger_idx] + "_joint_" + std::to_string(joint_idx + 1);

      /// @note unfortunately, the StateInterface constructor does not allow for a const pointer
      auto * joint_state = const_cast<double *>(&hand_states[finger_idx][joint_idx]);
      auto state = hardware_interface::StateInterface(joint_name, "position", joint_state);

      states.push_back(std::move(state));
    }
  }

  return states;
}

std::vector<hardware_interface::CommandInterface> AllegroHandSystem::export_command_interfaces()
{
  auto & hand_commands = driver_->hand_torque_commands();
  std::vector<hardware_interface::CommandInterface> commands;

  for (auto finger_idx = 0u; finger_idx < allegro_hand_driver::kNumFingers; ++finger_idx) {
    for (auto joint_idx = 0u; joint_idx < allegro_hand_driver::kNumJoints; ++joint_idx) {
      const auto joint_name = kFingerNames[finger_idx] + "_joint_" + std::to_string(joint_idx + 1);

      auto & joint_command = hand_commands[finger_idx][joint_idx];

      // force command to NaN if it has no value, otherwise we can not safely referece it below
      if (!joint_command.has_value()) {
        joint_command = kNaN;
      }

      auto command = hardware_interface::CommandInterface(
        joint_name, "effort",
        &joint_command.value());

      commands.push_back(std::move(command));
    }
  }

  return commands;
}

hardware_interface::return_type AllegroHandSystem::read(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  driver_->update();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type AllegroHandSystem::write(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  return hardware_interface::return_type::OK;
}

}  // namespace allegro_hand_system

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  allegro_hand_system::AllegroHandSystem,
  hardware_interface::SystemInterface)
