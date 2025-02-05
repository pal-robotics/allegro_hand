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

#include "pal_statistics/pal_statistics_macros.hpp"

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/time.hpp"

#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace allegro_hand_system
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

constexpr auto kNaN = std::numeric_limits<double>::quiet_NaN();

constexpr auto kCanDeviceName = "can_device";
constexpr auto kSideName = "side";

constexpr auto kCanDevice = "can0";
constexpr auto kSide = "";

static const std::vector<std::string> kFingers = {"finger_1", "finger_2", "finger_3", "thumb"};
static const std::vector<std::string> kJoints = {"rotatory", "flexor_1", "flexor_2", "flexor_3"};

AllegroHandSystem::AllegroHandSystem()
: node_(nullptr),
  driver_(nullptr),
  can_device_(kCanDevice),
  side_(kSide),
  joint_prefix_("gripper_"),
  velocity_placeholder_(kNaN),
  effort_placeholder_(kNaN),
  diagnostics_(),
  diagnostics_data_(),
  statistics_topic_(),
  do_run_(false),
  runner_thread_()
{
}

AllegroHandSystem::~AllegroHandSystem()
{
  do_run_ = false;
  if (runner_thread_.joinable()) {
    runner_thread_.join();
  }
}

CallbackReturn AllegroHandSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  /// @note this allows for mock injection when testing
  if (!node_) {
    node_ = std::make_shared<rclcpp::Node>(info.name);
  }
  const auto can_device = info.hardware_parameters.find(kCanDeviceName);
  if (can_device != info.hardware_parameters.end()) {
    can_device_ = can_device->second;
  }

  const auto side = info.hardware_parameters.find(kSideName);
  if (side != info.hardware_parameters.end()) {
    side_ = side->second;
  }
  if (!side_.empty()) {
    joint_prefix_ += side_ + "_";
  }
  /// @note this allows for mock injection when testing
  if (!driver_) {
    auto logger = std::make_shared<rclcpp::Logger>(node_->get_logger().get_child("driver"));
    auto clock = node_->get_clock();
    driver_ = std::make_shared<allegro_hand_driver::AllegroHandDriver>(logger, clock);
  }

  /// @note this allows for mock injection when testing
  if (!diagnostics_) {
    diagnostics_ = std::make_unique<allegro_hand_diagnostics::AllegroHandDiagnostics>(
      node_->get_node_base_interface(), node_->get_node_clock_interface(),
      node_->get_node_logging_interface(), node_->get_node_parameters_interface(),
      node_->get_node_timers_interface(), node_->get_node_topics_interface());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  driver_->set_can_interface_name(can_device_);

  if (!driver_->configure()) {
    return CallbackReturn::FAILURE;
  }

  diagnostics_->set_hardware_id(side_ + " hand");


  statistics_topic_ = get_name() + side_ + "_statistics";
  REGISTER_VARIABLE(
    node_, statistics_topic_,
    "allegro_hand_" + side_ + ".temperature", &diagnostics_data_.temperature_, nullptr);

  for (size_t i = 0; i < allegro_hand_driver::kNumFingers; ++i) {
    REGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint1",
      &diagnostics_data_.temperature_states_[i][allegro_hand_driver::kJoint1], nullptr);
    REGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint2",
      &diagnostics_data_.temperature_states_[i][allegro_hand_driver::kJoint2], nullptr);
    REGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint3",
      &diagnostics_data_.temperature_states_[i][allegro_hand_driver::kJoint3], nullptr);
    REGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint4",
      &diagnostics_data_.temperature_states_[i][allegro_hand_driver::kJoint4], nullptr);
  }
  START_PUBLISH_THREAD(node_->shared_from_this(), statistics_topic_);


  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  driver_->cleanup();

  driver_.reset();
  diagnostics_.reset();
  UNREGISTER_VARIABLE(
    node_, statistics_topic_, "allegro_hand_" + side_ + ".temperature");

  for (size_t i = 0; i < allegro_hand_driver::kNumFingers; ++i) {
    UNREGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint1");
    UNREGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint2");
    UNREGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint3");
    UNREGISTER_VARIABLE(
      node_->shared_from_this(), statistics_topic_,
      "allegro_hand_" + side_ + ".temperature_states.finger" + std::to_string(i + 1) + ".joint4");
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  auto runner = [&]() {
      const auto period = 0.01;

      const auto period_duration = std::chrono::duration<double>(period);
      auto wake_up = std::chrono::high_resolution_clock::now() + period_duration;

      while (do_run_ && rclcpp::ok()) {
        std::this_thread::sleep_until(wake_up);
        wake_up = wake_up + period_duration;
        rclcpp::spin_some(node_);
      }
    };

  do_run_ = true;
  runner_thread_ = std::thread(runner);
  diagnostics_->start();
  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandSystem::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  do_run_ = false;
  if (runner_thread_.joinable()) {
    runner_thread_.join();
  }

  diagnostics_->stop();
  STOP_PUBLISHER_THREAD(node_, statistics_topic_);

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> AllegroHandSystem::export_state_interfaces()
{
  const auto & hand_states = driver_->hand_position_states();
  std::vector<hardware_interface::StateInterface> states;

  for (auto finger_idx = 0u; finger_idx < allegro_hand_driver::kNumFingers; ++finger_idx) {
    for (auto joint_idx = 0u; joint_idx < allegro_hand_driver::kNumJoints; ++joint_idx) {
      const auto joint_name =
        joint_prefix_ + kFingers[finger_idx] + "_" + kJoints[joint_idx] + "_joint";

      /// @note unfortunately, the StateInterface constructor does not allow for a const pointer
      auto * joint_state = const_cast<double *>(&hand_states[finger_idx][joint_idx]);

      auto position_state =
        hardware_interface::StateInterface(joint_name, "position", joint_state);

      /// @note allegro does not provide velocity or effort feedback, but we make up the interfaces
      /// anyways since these are pretty standard and a lot of controllers expect them
      auto velocity_state = hardware_interface::StateInterface(
        joint_name, "velocity",
        &velocity_placeholder_);
      auto effort_state = hardware_interface::StateInterface(
        joint_name, "effort",
        &effort_placeholder_);

      states.push_back(std::move(position_state));
      states.push_back(std::move(velocity_state));
      states.push_back(std::move(effort_state));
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
      const auto joint_name =
        joint_prefix_ + kFingers[finger_idx] + "_" + kJoints[joint_idx] + "_joint";

      auto * joint_command = &hand_commands[finger_idx][joint_idx];

      auto command = hardware_interface::CommandInterface(joint_name, "effort", joint_command);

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

  diagnostics_data_.heartbeat_ = driver_->heartbeat();
  diagnostics_data_.hardware_version_ = driver_->hardware_version();
  diagnostics_data_.firmware_version_ = driver_->firmware_version();
  diagnostics_data_.hand_side_ = driver_->hand_side();
  diagnostics_data_.temperature_ = driver_->temperature();
  diagnostics_data_.temperature_states_ = driver_->hand_temperature_states();

  diagnostics_->update_diagnostics(diagnostics_data_);
  PUBLISH_ASYNC_STATISTICS(node_->shared_from_this(), statistics_topic_);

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
