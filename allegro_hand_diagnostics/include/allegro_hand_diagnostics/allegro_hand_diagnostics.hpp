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

#include <memory>
#include <mutex>
#include <string>

#include "diagnostic_updater/diagnostic_status_wrapper.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"

#include "rclcpp/node.hpp"

namespace allegro_hand_diagnostics
{

struct Diagnostics
{
  Diagnostics() = default;

  std::string hardware_version_;
  std::string firmware_version_;
  std::string hand_side_;
  uint8_t temperature_;
};

class AllegroHandDiagnostics
{
public:
  explicit AllegroHandDiagnostics(rclcpp::Node::SharedPtr node);

  std::string hardware_id() const;
  void set_hardware_id(const std::string & hardware_id);

  bool start();
  void stop();

  /// Update the diagnostics.
  /// \param diagnostics The new diagnostics.
  /// \return True if the diagnostics were updated.
  /// \return False if the diagnostics are being accessed by another thread and cannot be updated.
  /// \note This method is thread-safe and real-time safe.
  bool update_diagnostics(const Diagnostics & diagnostics);

protected:
  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & diags);

  void produce_information(diagnostic_updater::DiagnosticStatusWrapper & diags);

protected:
  rclcpp::Node::SharedPtr node_;

  Diagnostics diagnostics_;
  std::mutex diagnostics_mutex_;

  std::unique_ptr<diagnostic_updater::Updater> diagnostics_updater_;

  std::string hardware_id_;
};

}  // namespace allegro_hand_diagnostics

#endif  // ALLEGRO_HAND_DIAGNOSTICS__ALLEGRO_HAND_DIAGNOSTICS_HPP_
