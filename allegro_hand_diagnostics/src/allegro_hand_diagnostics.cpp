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

#include "allegro_hand_diagnostics/allegro_hand_diagnostics.hpp"

#include <mutex>
#include <sstream>
#include <string>

#include "diagnostic_updater/diagnostic_status_wrapper.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"

#include "rclcpp/node.hpp"

namespace allegro_hand_diagnostics
{

AllegroHandDiagnostics::AllegroHandDiagnostics(
  std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> base_interface,
  std::shared_ptr<rclcpp::node_interfaces::NodeClockInterface> clock_interface,
  std::shared_ptr<rclcpp::node_interfaces::NodeLoggingInterface> logging_interface,
  std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> parameters_interface,
  std::shared_ptr<rclcpp::node_interfaces::NodeTimersInterface> timers_interface,
  std::shared_ptr<rclcpp::node_interfaces::NodeTopicsInterface> topics_interface)
: base_interface_(base_interface),
  clock_interface_(clock_interface),
  logging_interface_(logging_interface),
  parameters_interface_(parameters_interface),
  timers_interface_(timers_interface),
  topics_interface_(topics_interface),
  diagnostics_(),
  diagnostics_mutex_(),
  diagnostics_updater_(),
  hardware_id_("")
{
}

std::string AllegroHandDiagnostics::hardware_id() const
{
  return hardware_id_;
}

void AllegroHandDiagnostics::set_hardware_id(const std::string & hardware_id)
{
  hardware_id_ = hardware_id;
}

bool AllegroHandDiagnostics::start()
{
  diagnostics_updater_ = std::make_unique<diagnostic_updater::Updater>(
    base_interface_, clock_interface_, logging_interface_,
    parameters_interface_, timers_interface_, topics_interface_);

  diagnostics_updater_->setHardwareID(hardware_id_);

  diagnostics_updater_->add("Hand status", this, &AllegroHandDiagnostics::produce_diagnostics);

  return true;
}

void AllegroHandDiagnostics::stop()
{
  diagnostics_updater_.reset();
}

bool AllegroHandDiagnostics::update_diagnostics(const Diagnostics & diagnostics)
{
  std::unique_lock lock(diagnostics_mutex_, std::try_to_lock);
  if (lock.owns_lock()) {
    diagnostics_ = diagnostics;
    return true;
  }
  return false;
}

void AllegroHandDiagnostics::produce_diagnostics(
  diagnostic_updater::DiagnosticStatusWrapper & diags)
{
  produce_information(diags);
  produce_heartbeat(diags);
  produce_temperatures(diags);
}

void AllegroHandDiagnostics::produce_heartbeat(
  diagnostic_updater::DiagnosticStatusWrapper & diags)
{
  std::unique_lock lock(diagnostics_mutex_);

  auto heartbeat_diff = [](allegro_hand_driver::time_point heartbeat)
    {
      const auto now = allegro_hand_driver::clock::now();
      const auto diff = now - heartbeat;
      const auto diff_ms = std::chrono::duration_cast<std::chrono::milliseconds>(diff);
      return diff_ms;
    };

  const auto since_heartbeat = heartbeat_diff(diagnostics_.heartbeat_);

  if (since_heartbeat < std::chrono::milliseconds(5000)) {
    diags.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Device is responding");
  } else {
    diags.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Device is not responding");
  }

  diags.add("Last heartbeat", std::to_string(since_heartbeat.count()) + " ms ago");
}

void AllegroHandDiagnostics::produce_information(
  diagnostic_updater::DiagnosticStatusWrapper & diags)
{
  std::unique_lock lock(diagnostics_mutex_);

  diags.add("Hardware version", diagnostics_.hardware_version_);
  diags.add("Firmware version", diagnostics_.firmware_version_);
  diags.add("Hand side", diagnostics_.hand_side_);
  diags.add("Temperature", std::to_string(diagnostics_.temperature_) + " ºC");
}

void AllegroHandDiagnostics::produce_temperatures(
  diagnostic_updater::DiagnosticStatusWrapper & diags)
{
  std::unique_lock lock(diagnostics_mutex_);

  const auto & temperature_states = diagnostics_.temperature_states_;
  const auto finger_temps = [&](unsigned int finger_index) -> std::string
    {
      std::stringstream ss;
      ss << "[";
      ss << temperature_states[finger_index][allegro_hand_driver::kJoint1] << ", ";
      ss << temperature_states[finger_index][allegro_hand_driver::kJoint2] << ", ";
      ss << temperature_states[finger_index][allegro_hand_driver::kJoint3] << ", ";
      ss << temperature_states[finger_index][allegro_hand_driver::kJoint4];
      ss << "]";
      return ss.str();
    };

  diags.add("Thumb temperatures", finger_temps(allegro_hand_driver::kFingerThumb));
  diags.add("Index temperatures", finger_temps(allegro_hand_driver::kFingerIndex));
  diags.add("Middle temperatures", finger_temps(allegro_hand_driver::kFingerMiddle));
  diags.add("Ring temperatures", finger_temps(allegro_hand_driver::kFingerRing));
}

}  // namespace allegro_hand_diagnostics
