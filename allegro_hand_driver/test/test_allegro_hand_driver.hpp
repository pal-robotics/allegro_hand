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

#ifndef TEST_ALLEGRO_HAND_DRIVER_HPP_
#define TEST_ALLEGRO_HAND_DRIVER_HPP_

#include <memory>

#include "gmock/gmock.h"

#include "gtest/gtest.h"

#include "allegro_hand_driver/allegro_hand_driver.hpp"

// forward declarations
namespace rclcpp
{
class Clock;
class Logger;
}  // namespace rclcpp

// forward declarations
class CanSocketMock;
class AllegroHandProtocolMock;

// subclassing and friending so we can access protected members
class FriendAllegroHandDriver : public allegro_hand_driver::AllegroHandDriver
{
  friend class AllegroHandDriverTest;

public:
  explicit FriendAllegroHandDriver(
    std::shared_ptr<rclcpp::Logger> logger,
    std::shared_ptr<rclcpp::Clock> clock)
  : allegro_hand_driver::AllegroHandDriver(logger, clock)
  {}
  ~FriendAllegroHandDriver() = default;
};

class AllegroHandDriverTest : public ::testing::Test
{
public:
  static void SetUpTestCase();
  static void TearDownTestCase();

  void SetUp();
  void TearDown();

  void test_configure();
  void test_cleanup();

  void test_can_interface_name();

  void test_set_servo_on();
  void test_set_servo_off();

  void test_servo_status();
  void test_is_ready();

  void test_hand_position_status();
  void test_hand_temperature_states();
  void test_hand_torque_commands();
  void test_hand_position_commands();

  void test_init_joint_data();

  void test_process_frames();
  void test_process_frame();

  void test_process_information();
  void test_process_information_unsupported_version();
  void test_process_serial_number();
  void test_process_finger_position();
  void test_process_finger_temperature();
  void test_process_status();

  void test_update_information();
  void test_update_serial_number();
  void test_update_ready();

  void test_request_servo_on();
  void test_request_servo_off();
  void test_request_information();
  void test_request_serial_number();
  void test_request_periodic_read();
  void test_request_status();

  void test_process_servo_command_no_command();
  void test_process_servo_command_servo_on();
  void test_process_servo_command_servo_on_clear_faults();
  void test_process_servo_command_servo_off();

  void test_check_response_no_response_yet();
  void test_check_response_no_heartbeat();
  void test_check_response_heartbeat();
  void test_check_response_old_heartbeat();
  void test_check_response_recover_after_no_responose();

protected:
  std::unique_ptr<FriendAllegroHandDriver> driver_;
  std::shared_ptr<CanSocketMock> io_mock_;
  std::shared_ptr<AllegroHandProtocolMock> protocol_mock_;
};

#endif  // TEST_ALLEGRO_HAND_DRIVER_HPP_
