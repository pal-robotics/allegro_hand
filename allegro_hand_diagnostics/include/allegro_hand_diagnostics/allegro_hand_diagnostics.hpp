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

#ifndef ALLEGRO_HAND_DIAGNOSTICS__ALLEGRO_HAND_DIAGNOSTICS_HPP_
#define ALLEGRO_HAND_DIAGNOSTICS__ALLEGRO_HAND_DIAGNOSTICS_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "diagnostic_updater/diagnostic_status_wrapper.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"

#include "rclcpp/node.hpp"

namespace allegro_hand_diagnostics
{

struct Diagnostics
{
  Diagnostics() = default;

  allegro_hand_driver::time_point heartbeat_;
  std::string hardware_version_;
  std::string firmware_version_;
  std::string hand_side_;
  uint8_t temperature_;

  allegro_hand_driver::AllegroHandDriverInterface::HandStatus temperature_states_;
};

class AllegroHandDiagnosticsInterface
{
public:
  virtual ~AllegroHandDiagnosticsInterface() = default;

  virtual std::string hardware_id() const = 0;
  virtual void set_hardware_id(const std::string & hardware_id) = 0;

  virtual bool start() = 0;
  virtual void stop() = 0;

  virtual bool update_diagnostics(const Diagnostics & diagnostics) = 0;
};

class AllegroHandDiagnostics : public AllegroHandDiagnosticsInterface
{
public:
  template<class NodeT>
  explicit AllegroHandDiagnostics(NodeT node)
  : AllegroHandDiagnostics(
      node->get_node_base_interface(),
      node->get_node_clock_interface(),
      node->get_node_logging_interface(),
      node->get_node_parameters_interface(),
      node->get_node_timers_interface(),
      node->get_node_topics_interface())
  {}

  AllegroHandDiagnostics(
    std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> base_interface,
    std::shared_ptr<rclcpp::node_interfaces::NodeClockInterface> clock_interface,
    std::shared_ptr<rclcpp::node_interfaces::NodeLoggingInterface> logging_interface,
    std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> parameters_interface,
    std::shared_ptr<rclcpp::node_interfaces::NodeTimersInterface> timers_interface,
    std::shared_ptr<rclcpp::node_interfaces::NodeTopicsInterface> topics_interface);


  std::string hardware_id() const override;
  void set_hardware_id(const std::string & hardware_id) override;

  bool start() override;
  void stop() override;

  /// Update the diagnostics.
  /// \param diagnostics The new diagnostics.
  /// \return True if the diagnostics were updated.
  /// \return False if the diagnostics are being accessed by another thread and cannot be updated.
  /// \note This method is thread-safe and real-time safe.
  bool update_diagnostics(const Diagnostics & diagnostics) override;

protected:
  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & diags);

  void produce_heartbeat(diagnostic_updater::DiagnosticStatusWrapper & diags);
  void produce_information(diagnostic_updater::DiagnosticStatusWrapper & diags);
  void produce_temperatures(diagnostic_updater::DiagnosticStatusWrapper & diags);

protected:
  std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> base_interface_;
  std::shared_ptr<rclcpp::node_interfaces::NodeClockInterface> clock_interface_;
  std::shared_ptr<rclcpp::node_interfaces::NodeLoggingInterface> logging_interface_;
  std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> parameters_interface_;
  std::shared_ptr<rclcpp::node_interfaces::NodeTimersInterface> timers_interface_;
  std::shared_ptr<rclcpp::node_interfaces::NodeTopicsInterface> topics_interface_;

  Diagnostics diagnostics_;
  std::mutex diagnostics_mutex_;

  std::unique_ptr<diagnostic_updater::Updater> diagnostics_updater_;

  std::string hardware_id_;
};

}  // namespace allegro_hand_diagnostics

#endif  // ALLEGRO_HAND_DIAGNOSTICS__ALLEGRO_HAND_DIAGNOSTICS_HPP_
