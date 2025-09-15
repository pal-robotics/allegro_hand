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

#include <limits>
#include <memory>
#include <vector>
#include <string>

#include "allegro_hand_diagnostics/allegro_hand_diagnostics.hpp"

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_helpers.hpp"

#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace allegro_hand_node
{

constexpr auto kNaN = std::numeric_limits<double>::quiet_NaN();

constexpr auto kCanDeviceName = "can_device";
constexpr auto kPeriodName = "period";
constexpr auto kPriorityName = "priority";
constexpr auto kSideName = "side";

constexpr auto kCanDevice = "can0";
constexpr auto kDefaultPeriod = 0.01;  // seconds
constexpr auto kDefaultPriority = 50;
constexpr auto kDefaultSide = "right";

static const std::vector<std::string> kJointNames = {
  "index_joint_1", "index_joint_2", "index_joint_3", "index_joint_4",
  "middle_joint_1", "middle_joint_2", "middle_joint_3", "middle_joint_4",
  "pinky_joint_1", "pinky_joint_2", "pinky_joint_3", "pinky_joint_4",
  "thumb_joint_1", "thumb_joint_2", "thumb_joint_3", "thumb_joint_4"};

AllegroHandNode::AllegroHandNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("allegro_hand_node",
    rclcpp::NodeOptions(options)
    .allow_undeclared_parameters(true)
    .automatically_declare_parameters_from_overrides(true)),
  driver_(nullptr),
  states_publisher_(nullptr),
  commands_subscription_(nullptr),
  commands_msg_(),
  commands_msg_mutex_(),
  runner_thread_(),
  do_run_(false),
  diagnostics_(),
  diagnostics_data_()
{
  if (!has_parameter(kCanDeviceName)) {
    declare_parameter(kCanDeviceName, kCanDevice);
  }

  if (!has_parameter(kPeriodName)) {
    declare_parameter(kPeriodName, kDefaultPeriod);
  }

  if (!has_parameter(kPriorityName)) {
    declare_parameter(kPriorityName, kDefaultPriority);
  }

  if (!has_parameter(kSideName)) {
    declare_parameter(kSideName, kDefaultSide);
  }
}

AllegroHandNode::~AllegroHandNode()
{
  do_run_ = false;
  if (runner_thread_.joinable()) {
    runner_thread_.join();
  }
}

CallbackReturn AllegroHandNode::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  /// @note this allows for mock injection when testing
  if (!driver_) {
    auto logger = std::make_shared<rclcpp::Logger>(get_logger().get_child("driver"));
    auto clock = get_clock();
    driver_ = std::make_shared<allegro_hand_driver::AllegroHandDriver>(logger, clock);
  }

  driver_->set_can_interface_name(get_parameter(kCanDeviceName).as_string());

  if (!driver_->configure()) {
    return CallbackReturn::FAILURE;
  }

  prepare_states_publisher();
  prepare_commands_subscriber();

  /// @note this allows for mock injection when testing
  if (!diagnostics_) {
    diagnostics_ = std::make_unique<allegro_hand_diagnostics::AllegroHandDiagnostics>(
      get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
      get_node_parameters_interface(), get_node_timers_interface(), get_node_topics_interface());
  }

  const auto hand_id = get_parameter(kSideName).as_string() + " hand";
  diagnostics_->set_hardware_id(hand_id);

  msg_.position.resize(allegro_hand_driver::kTotalDegreesOfFreedom);
  msg_.name.resize(allegro_hand_driver::kTotalDegreesOfFreedom);

  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandNode::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
  driver_->cleanup();

  diagnostics_.reset();
  driver_.reset();

  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandNode::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto runner = [&]() {
      // set sched fifo and priority
      auto priority = get_parameter(kPriorityName).as_int();
      if (realtime_tools::configure_sched_fifo(priority)) {
        RCLCPP_INFO(get_logger(), "Scheduler FIFO and priority set to %li", priority);
      } else {
        RCLCPP_WARN(get_logger(), "Failed to set scheduler and priority");
      }

      // execute at given period in a real-time thread
      const auto period = get_parameter(kPeriodName).as_double();
      RCLCPP_INFO(
        get_logger(), "Running hand loop at %i Hz...",
        static_cast<int>(1.0 / period));

      const auto period_duration = std::chrono::duration<double>(period);
      auto wake_up = std::chrono::high_resolution_clock::now() + period_duration;

      while (do_run_ && rclcpp::ok()) {
        update_commands();
        driver_->update();
        update_states();

        diagnostics_data_.heartbeat_ = driver_->heartbeat();
        diagnostics_data_.hardware_version_ = driver_->hardware_version();
        diagnostics_data_.firmware_version_ = driver_->firmware_version();
        diagnostics_data_.hand_side_ = driver_->hand_side();
        diagnostics_data_.temperature_ = driver_->temperature();
        diagnostics_data_.temperature_states_ = driver_->hand_temperature_states();

        diagnostics_->update_diagnostics(diagnostics_data_);

        std::this_thread::sleep_until(wake_up);
        wake_up = wake_up + period_duration;
      }
    };

  do_run_ = true;
  runner_thread_ = std::thread(runner);

  diagnostics_->start();

  return CallbackReturn::SUCCESS;
}

CallbackReturn AllegroHandNode::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  diagnostics_->stop();

  do_run_ = false;
  if (runner_thread_.joinable()) {
    runner_thread_.join();
  }

  return CallbackReturn::SUCCESS;
}

void AllegroHandNode::update_commands() noexcept
{
  std::unique_lock lock(commands_msg_mutex_, std::try_to_lock);
  if (lock.owns_lock() && commands_msg_) {
    auto & hand_torque_commands = driver_->hand_torque_commands();

    // map the joint commands to the driver data structure
    for (auto i = 0u; i < commands_msg_->name.size(); ++i) {
      const auto & joint_name = commands_msg_->name[i];
      const auto & joint_torque = commands_msg_->effort[i];

      const auto joint_index =
        std::find(kJointNames.begin(), kJointNames.end(), joint_name) - kJointNames.begin();
      const auto finger_index = joint_index / allegro_hand_driver::kNumJoints;
      const auto joint_in_finger = joint_index % allegro_hand_driver::kNumJoints;

      hand_torque_commands[finger_index][joint_in_finger] = joint_torque;
    }

    commands_msg_.reset();
  }
}

void AllegroHandNode::update_states() noexcept
{
  if (states_publisher_ && driver_) {
    msg_.header.stamp = get_clock()->now();

    // update the joint states message with the position of the fingers
    auto k = 0u;
    const auto & hand_position_states = driver_->hand_position_states();
    for (auto i = 0u; i < hand_position_states.size(); ++i) {
      const auto & finger_data = hand_position_states[i];
      for (auto j = 0u; j < finger_data.size(); ++j) {
        msg_.position[k] = finger_data[j];
        ++k;
      }
    }

    states_publisher_->try_publish(msg_);
  }
}

void AllegroHandNode::prepare_states_publisher()
{
  // create the publisher once only
  if (states_publisher_) {
    return;
  }

  auto publisher = create_publisher<StatesMsg>("~/joint_states", 1);
  states_publisher_ = std::make_shared<realtime_tools::RealtimePublisher<StatesMsg>>(publisher);

  // set the joint names
  states_publisher_->msg_.name = kJointNames;

  // preallocate the message arrays
  states_publisher_->msg_.position.resize(allegro_hand_driver::kTotalDegreesOfFreedom, kNaN);

  // no info of these types available
  states_publisher_->msg_.velocity.clear();
  states_publisher_->msg_.effort.clear();
}

void AllegroHandNode::prepare_commands_subscriber()
{
  // create the subscriber once only
  if (commands_subscription_) {
    return;
  }

  auto commands_callback = [&](CommandsMsg::SharedPtr msg)
    {
      if (msg->position.size() > 0) {
        RCLCPP_WARN(get_logger(), "Command message rejected, position interface not supported.");
        return;
      }

      if (msg->velocity.size() > 0) {
        RCLCPP_WARN(get_logger(), "Command message rejected, velocity interface not supported.");
        return;
      }

      if (msg->name.size() != msg->effort.size() ) {
        RCLCPP_WARN(
          get_logger(), "Command message rejected, name and effort arrays have different size.");
        return;
      }

      // check referenced joint exists
      for (const auto & joint_name : msg->name) {
        if (std::find(kJointNames.begin(), kJointNames.end(), joint_name) == kJointNames.end()) {
          RCLCPP_WARN(
            get_logger(), "Command message rejected, joint '%s' not found.", joint_name.c_str());
          return;
        }
      }

      std::unique_lock lock(commands_msg_mutex_);
      commands_msg_ = msg;
    };

  commands_subscription_ =
    create_subscription<CommandsMsg>("~/joint_commands", 1, commands_callback);
}

}  // namespace allegro_hand_node

RCLCPP_COMPONENTS_REGISTER_NODE(allegro_hand_node::AllegroHandNode)
