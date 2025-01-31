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
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "allegro_hand_driver/allegro_hand_protocol.hpp"

// forward declaration
class can_frame;

// forward declarations
namespace rclcpp
{
class Clock;
class Logger;
}  // namespace rclcpp

namespace allegro_hand_driver
{
// forward declarations
class CanSocketInterface;
class AllegroHandProtocolInterface;

using clock = std::chrono::steady_clock;
using time_point = clock::time_point;

class AllegroHandDriverInterface
{
public:
  using FingerStatus = std::array<double, kNumJoints>;
  using HandStatus = std::array<FingerStatus, kNumFingers>;

  using FingerCommands = std::array<double, kNumJoints>;
  using HandCommands = std::array<FingerCommands, kNumFingers>;

public:
  virtual ~AllegroHandDriverInterface() = default;

  virtual std::string hardware_version() const = 0;
  virtual std::string firmware_version() const = 0;
  virtual std::string hand_side() const = 0;
  virtual uint8_t temperature() const = 0;

  virtual bool configure() = 0;
  virtual void cleanup() = 0;

  virtual void update() = 0;

  virtual std::string can_interface_name() const = 0;
  virtual void set_can_interface_name(const std::string & name) = 0;

  virtual time_point heartbeat() const = 0;

  virtual bool set_servo_on() = 0;
  virtual bool set_servo_off() = 0;

  virtual bool servo_status() const = 0;

  virtual bool is_ready() const = 0;

  virtual bool is_fault() const = 0;

  virtual const HandStatus & hand_position_states() const = 0;
  virtual const HandStatus & hand_temperature_states() const = 0;

  virtual HandCommands & hand_torque_commands() = 0;
  virtual HandCommands & hand_position_commands() = 0;
};

class AllegroHandDriver : public AllegroHandDriverInterface
{
public:
  explicit AllegroHandDriver(
    std::shared_ptr<rclcpp::Logger> shared_logger,
    std::shared_ptr<rclcpp::Clock> shared_clock,
    bool auto_servo_on = true);
  virtual ~AllegroHandDriver();

  std::string hardware_version() const override;
  std::string firmware_version() const override;
  std::string hand_side() const override;
  uint8_t temperature() const override;

  bool configure() override;
  void cleanup() override;

  void update() override;

  std::string can_interface_name() const override;
  void set_can_interface_name(const std::string & name) override;

  time_point heartbeat() const override;

  bool set_servo_on() override;
  bool set_servo_off() override;

  /// @bug The hand does not properly report servo status, so this function always returns false
  bool servo_status() const override;

  bool is_ready() const override;

  bool is_fault() const override;

  const HandStatus & hand_position_states() const override;
  const HandStatus & hand_temperature_states() const override;

  HandCommands & hand_torque_commands() override;
  HandCommands & hand_position_commands() override;

protected:
  void init_joint_data();

  void process_frames();
  bool process_frame(const can_frame & frame);

  bool process_information(const can_frame & frame);
  bool process_serial_number(const can_frame & frame);
  bool process_finger_position(const can_frame & frame, unsigned int finger_index);
  bool process_finger_temperature(const can_frame & frame, unsigned int finger_index);
  bool process_status(const can_frame & frame);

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

  void check_response();

protected:
  std::shared_ptr<rclcpp::Logger> logger_;
  std::shared_ptr<rclcpp::Clock> clock_;
  std::shared_ptr<CanSocketInterface> io_;
  std::shared_ptr<AllegroHandProtocolInterface> protocol_;

  std::string can_interface_name_;

  std::optional<time_point> heartbeat_;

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

  HandStatus hand_position_status_;
  HandStatus hand_temperature_status_;
  HandCommands hand_torque_commands_;
  HandCommands hand_position_commands_;

  std::optional<bool> servo_command_;

  bool is_ready_;
  unsigned int information_counter_;

  bool waiting_for_response_;
  std::optional<bool> is_responsive_;
};

}  // namespace allegro_hand_driver

#endif  // ALLEGRO_HAND_DRIVER__ALLEGRO_HAND_DRIVER_HPP_
