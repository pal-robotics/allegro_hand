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

#ifndef ALLEGRO_HAND_DRIVER__ALLEGRO_HAND_DRIVER_HPP_
#define ALLEGRO_HAND_DRIVER__ALLEGRO_HAND_DRIVER_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "allegro_hand_driver/allegro_hand_protocol.hpp"

// forward declaration
class can_frame;

namespace rclcpp
{
// forward declaration
class Logger;
}  // namespace rclcpp

namespace allegro_hand_driver
{
// forward declarations
class CanSocketInterface;
class AllegroHandProtocolInterface;

class AllegroHandDriver
{
public:
  using FingerStatus = std::array<double, kNumJoints>;
  using FingersStatus = std::array<FingerStatus, kNumFingers>;

  using FingerCommands = std::array<std::optional<double>, kNumJoints>;
  using FingersCommands = std::array<FingerCommands, kNumFingers>;

public:
  explicit AllegroHandDriver(std::shared_ptr<rclcpp::Logger> logger);
  virtual ~AllegroHandDriver();

  bool configure();
  void cleanup();

  void update();

  std::string can_interface_name() const;
  void set_can_interface_name(const std::string & name);

  bool set_servo_on();
  bool set_servo_off();

  /// @bug The hand does not properly report servo status, so this function always returns false
  bool servo_status() const;

  bool is_ready() const;

  const FingersStatus & fingers_position_status() const;

  FingersCommands & fingers_torque_commands();
  FingersCommands & fingers_position_commands();

protected:
  void init_joint_data();

  void process_frames();
  void process_frame(const can_frame & frame);

  void process_information(const can_frame & frame);
  void process_serial_number(const can_frame & frame);
  void process_finger_position(const can_frame & frame, unsigned int finger_index);
  void process_status(const can_frame & frame);

  void update_information();
  void update_serial_number();
  void update_ready();

  void request_servo_on();
  void request_servo_off();
  void request_information();
  void request_serial_number();
  void request_periodic_read();
  void request_status();

  void process_commands();
  void process_servo_command();
  void process_torque_commands();
  void process_position_commands();

protected:
  std::shared_ptr<rclcpp::Logger> logger_;
  std::shared_ptr<CanSocketInterface> io_;
  std::shared_ptr<AllegroHandProtocolInterface> protocol_;

  std::string can_interface_name_;
  uint8_t device_id_;

  bool periodic_data_set_;

  // device information
  std::string hardware_version_;
  std::string firmware_version_;
  std::string hand_side_;
  uint8_t temperature_;

  bool servo_status_;
  std::optional<bool> is_fault_;

  std::string serial_number_;

  FingersStatus fingers_position_status_;
  FingersCommands fingers_torque_commands_;
  FingersCommands fingers_position_commands_;

  std::optional<bool> servo_command_;

  bool is_ready_;
  unsigned int information_counter_;
};

}  // namespace allegro_hand_driver

#endif  // ALLEGRO_HAND_DRIVER__ALLEGRO_HAND_DRIVER_HPP_
