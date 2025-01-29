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

#include "test_allegro_hand_driver.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "gmock/gmock.h"

#include "gtest/gtest.h"

#include "allegro_hand_driver/allegro_hand_driver.hpp"
#include "allegro_hand_driver/allegro_hand_protocol.hpp"
#include "allegro_hand_driver/can_socket.hpp"

#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/utilities.hpp"

using ::testing::DoAll;
using ::testing::Return;
using ::testing::SetArgReferee;
using ::testing::_;

class CanSocketMock : public allegro_hand_driver::CanSocketInterface
{
public:
  MOCK_METHOD(bool, can_open, (const std::string & name), (override));
  MOCK_METHOD(void, can_close, (), (override));
  MOCK_METHOD(bool, read_frame, (can_frame & frame), (const, override));
  MOCK_METHOD(bool, write_frame, (can_frame & frame), (override));
};

class AllegroHandProtocolMock : public allegro_hand_driver::AllegroHandProtocolInterface
{
public:
  MOCK_METHOD(void, create_servo_on_request, (can_frame &, uint8_t), (override));
  MOCK_METHOD(void, create_servo_off_request, (can_frame &, uint8_t), (override));
  MOCK_METHOD(
    void, create_set_torque_finger_request,
    (can_frame &, uint8_t, uint8_t, double, double, double, double), (override));
  MOCK_METHOD(
    void, create_set_position_finger_request,
    (can_frame &, uint8_t, uint8_t, double, double, double, double), (override));
  MOCK_METHOD(
    void, create_periodic_read_request,
    (can_frame &, uint8_t, uint16_t, uint16_t, uint16_t, uint16_t), (override));
  MOCK_METHOD(void, create_information_request, (can_frame &, uint8_t), (override));
  MOCK_METHOD(void, create_serial_number_request, (can_frame &, uint8_t), (override));
  MOCK_METHOD(void, create_status_request, (can_frame &, uint8_t), (override));
  MOCK_METHOD(
    bool, parse_information,
    (const can_frame &, uint16_t &, uint16_t &, uint8_t &, uint8_t &, uint8_t &), (override));
  MOCK_METHOD(bool, parse_serial_number, (const can_frame &, std::string &), (override));
  MOCK_METHOD(
    bool, parse_finger_position,
    (const can_frame &, double &, double &, double &, double &), (override));
  MOCK_METHOD(
    bool, parse_finger_temperature,
    (const can_frame &, double &, double &, double &, double &), (override));
  MOCK_METHOD(bool, parse_status, (const can_frame &, uint8_t &), (override));
};

void AllegroHandDriverTest::SetUpTestCase()
{
  rclcpp::init(0, nullptr);
}

void AllegroHandDriverTest::TearDownTestCase()
{
  rclcpp::shutdown();
}

void AllegroHandDriverTest::SetUp()
{
  io_mock_ = std::make_shared<CanSocketMock>();
  protocol_mock_ = std::make_shared<AllegroHandProtocolMock>();

  auto logger = std::make_shared<rclcpp::Logger>(rclcpp::get_logger("AllegroHandDriverTest"));
  auto clock = std::make_shared<rclcpp::Clock>();
  driver_ = std::make_unique<FriendAllegroHandDriver>(logger, clock);

  driver_->io_ = io_mock_;
  driver_->protocol_ = protocol_mock_;
}

void AllegroHandDriverTest::TearDown()
{
  driver_.reset(nullptr);
}

void AllegroHandDriverTest::test_configure()
{
  EXPECT_CALL(*io_mock_, can_open(_)).Times(2).WillOnce(Return(false)).WillOnce(Return(true));

  ASSERT_FALSE(driver_->configure());
  ASSERT_TRUE(driver_->configure());
}

void AllegroHandDriverTest::test_cleanup()
{
  EXPECT_CALL(*io_mock_, can_close()).Times(1);
  driver_->cleanup();
}

void AllegroHandDriverTest::test_can_interface_name()
{
  // default value
  ASSERT_EQ(driver_->can_interface_name(), "can0");

  driver_->set_can_interface_name("can1");
  ASSERT_EQ(driver_->can_interface_name(), "can1");
}

void AllegroHandDriverTest::test_set_servo_on()
{
  ASSERT_FALSE(driver_->set_servo_on());

  driver_->is_ready_ = true;
  ASSERT_TRUE(driver_->set_servo_on());
}

void AllegroHandDriverTest::test_set_servo_off()
{
  // always able to turn servo off
  ASSERT_TRUE(driver_->set_servo_off());
}

void AllegroHandDriverTest::test_servo_status()
{
  ASSERT_FALSE(driver_->servo_status());
  driver_->servo_status_ = true;
  ASSERT_TRUE(driver_->servo_status());
}

void AllegroHandDriverTest::test_is_ready()
{
  ASSERT_FALSE(driver_->is_ready());
  driver_->is_ready_ = true;
  ASSERT_TRUE(driver_->is_ready());
}

void AllegroHandDriverTest::test_hand_position_status()
{
  const auto states = driver_->hand_position_states();

  ASSERT_EQ(states.size(), allegro_hand_driver::kNumFingers);
  for (const auto & finger : states) {
    ASSERT_EQ(finger.size(), allegro_hand_driver::kNumJoints);
    for (const auto & joint : finger) {
      // default value
      ASSERT_TRUE(std::isnan(joint));
    }
  }
}

void AllegroHandDriverTest::test_hand_temperature_states()
{
  const auto states = driver_->hand_temperature_states();

  ASSERT_EQ(states.size(), allegro_hand_driver::kNumFingers);
  for (const auto & finger : states) {
    ASSERT_EQ(finger.size(), allegro_hand_driver::kNumJoints);
    for (const auto & joint : finger) {
      // default value
      ASSERT_TRUE(std::isnan(joint));
    }
  }
}

void AllegroHandDriverTest::test_hand_torque_commands()
{
  const auto commands = driver_->hand_torque_commands();

  ASSERT_EQ(commands.size(), allegro_hand_driver::kNumFingers);
  for (const auto & command : commands) {
    ASSERT_EQ(command.size(), allegro_hand_driver::kNumJoints);
    for (const auto & joint : command) {
      // default value
      ASSERT_DOUBLE_EQ(joint, 0.0);
    }
  }
}

void AllegroHandDriverTest::test_hand_position_commands()
{
  const auto commands = driver_->hand_position_commands();

  ASSERT_EQ(commands.size(), allegro_hand_driver::kNumFingers);
  for (const auto & command : commands) {
    ASSERT_EQ(command.size(), allegro_hand_driver::kNumJoints);
    for (const auto & joint : command) {
      // default value
      ASSERT_TRUE(std::isnan(joint));
    }
  }
}

void AllegroHandDriverTest::test_init_joint_data()
{
  auto fill_with_zeros = [](auto & data) {
      for (auto & finger : data) {
        for (auto & joint : finger) {
          joint = 0.0;
        }
      }
    };

  fill_with_zeros(driver_->hand_position_status_);
  fill_with_zeros(driver_->hand_torque_commands_);
  fill_with_zeros(driver_->hand_position_commands_);

  // test data is being reset
  driver_->init_joint_data();

  for (const auto & finger : driver_->hand_position_status_) {
    for (const auto & joint : finger) {
      ASSERT_TRUE(std::isnan(joint));
    }
  }

  for (const auto & finger : driver_->hand_torque_commands_) {
    for (const auto & joint : finger) {
      ASSERT_DOUBLE_EQ(joint, 0.0);
    }
  }

  for (const auto & finger : driver_->hand_position_commands_) {
    for (const auto & joint : finger) {
      ASSERT_TRUE(std::isnan(joint));
    }
  }
}

void AllegroHandDriverTest::test_process_frames()
{
  EXPECT_CALL(*protocol_mock_, parse_status(_, _)).Times(2);

  can_frame serial_frame{};
  serial_frame.can_id = allegro_hand_driver::kStatus;
  serial_frame.len = allegro_hand_driver::kStatusLength;
  EXPECT_CALL(*io_mock_, read_frame(_))
  .Times(3)
  .WillOnce(DoAll(SetArgReferee<0>(serial_frame), Return(true)))
  .WillOnce(DoAll(SetArgReferee<0>(serial_frame), Return(true)))
  .WillOnce(Return(false));

  driver_->process_frames();
}

void AllegroHandDriverTest::test_process_frame()
{
  can_frame frame{};

  EXPECT_CALL(*protocol_mock_, parse_information(_, _, _, _, _, _)).Times(1).
  WillOnce(
    DoAll(
      SetArgReferee<1>(0x0309),
      SetArgReferee<2>(0x0102),
      SetArgReferee<3>(1),
      SetArgReferee<4>(45u),
      SetArgReferee<5>(0xFF),
      Return(true)));

  EXPECT_CALL(*protocol_mock_, parse_serial_number(_, _))
  .Times(1).WillOnce(Return(true));

  EXPECT_CALL(*protocol_mock_, parse_finger_position(_, _, _, _, _))
  .Times(4).WillRepeatedly(Return(true));

  EXPECT_CALL(*protocol_mock_, parse_status(_, _))
  .Times(1).WillOnce(Return(true));

  ASSERT_FALSE(driver_->process_frame(frame));

  frame.can_id = allegro_hand_driver::kInformation;
  // throws since hardware version parsed is not supported
  ASSERT_THROW(driver_->process_frame(frame), std::runtime_error);

  frame.can_id = allegro_hand_driver::kSerial;
  ASSERT_TRUE(driver_->process_frame(frame));

  frame.can_id = allegro_hand_driver::kPositionFinger1;
  ASSERT_TRUE(driver_->process_frame(frame));

  frame.can_id = allegro_hand_driver::kPositionFinger2;
  ASSERT_TRUE(driver_->process_frame(frame));

  frame.can_id = allegro_hand_driver::kPositionFinger3;
  ASSERT_TRUE(driver_->process_frame(frame));

  frame.can_id = allegro_hand_driver::kPositionFinger4;
  ASSERT_TRUE(driver_->process_frame(frame));

  frame.can_id = allegro_hand_driver::kStatus;
  ASSERT_TRUE(driver_->process_frame(frame));
}

void AllegroHandDriverTest::test_process_information()
{
  can_frame frame{};

  EXPECT_CALL(
    *protocol_mock_,
    parse_information(_, _, _, _, _, _))
  .Times(2).
  WillOnce(Return(false)).
  WillOnce(
    DoAll(
      SetArgReferee<1>(0x0405),
      SetArgReferee<2>(0x0102),
      SetArgReferee<3>(1),
      SetArgReferee<4>(45u),
      SetArgReferee<5>(0xFF),
      Return(true)));

  ASSERT_EQ(driver_->heartbeat(), allegro_hand_driver::time_point());

  const auto before_frame = allegro_hand_driver::clock::now();

  driver_->waiting_for_response_ = true;

  ASSERT_TRUE(driver_->hardware_version_.empty());
  ASSERT_FALSE(driver_->process_information(frame));
  ASSERT_TRUE(driver_->waiting_for_response_);
  ASSERT_TRUE(driver_->hardware_version_.empty());

  ASSERT_TRUE(driver_->process_information(frame));
  ASSERT_FALSE(driver_->waiting_for_response_);
  ASSERT_EQ(driver_->hardware_version_, "4.5");
  ASSERT_EQ(driver_->firmware_version_, "1.2");
  ASSERT_EQ(driver_->hand_side_, "left");
  ASSERT_EQ(driver_->temperature_, 45u);
  ASSERT_TRUE(driver_->servo_status_);
  ASSERT_TRUE(driver_->is_fault_);

  ASSERT_GE(driver_->heartbeat(), before_frame);
}

void AllegroHandDriverTest::test_process_information_unsupported_version()
{
  can_frame frame{};

  EXPECT_CALL(
    *protocol_mock_,
    parse_information(_, _, _, _, _, _))
  .Times(1).
  WillOnce(
    DoAll(
      SetArgReferee<1>(0x0309),
      SetArgReferee<2>(0x0102),
      SetArgReferee<3>(1),
      SetArgReferee<4>(45u),
      SetArgReferee<5>(0xFF),
      Return(true)));

  // throws since hardware version parsed is not supported
  ASSERT_THROW(driver_->process_information(frame), std::runtime_error);
}

void AllegroHandDriverTest::test_process_serial_number()
{
  can_frame frame{};

  EXPECT_CALL(
    *protocol_mock_,
    parse_serial_number(_, _))
  .Times(2).
  WillOnce(Return(false)).
  WillOnce(
    DoAll(
      SetArgReferee<1>("1234"),
      Return(true)));

  ASSERT_TRUE(driver_->serial_number_.empty());
  ASSERT_FALSE(driver_->process_serial_number(frame));
  ASSERT_TRUE(driver_->serial_number_.empty());

  ASSERT_TRUE(driver_->process_serial_number(frame));
  ASSERT_EQ(driver_->serial_number_, "1234");
}

void AllegroHandDriverTest::test_process_finger_position()
{
  can_frame frame{};

  EXPECT_CALL(
    *protocol_mock_,
    parse_finger_position(_, _, _, _, _))
  .Times(2).
  WillOnce(Return(false)).
  WillOnce(
    DoAll(
      SetArgReferee<1>(1.0),
      SetArgReferee<2>(2.0),
      SetArgReferee<3>(3.0),
      SetArgReferee<4>(4.0),
      Return(true)));

  const auto & position = driver_->hand_position_states();

  ASSERT_TRUE(std::isnan(position[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint1]));
  ASSERT_FALSE(driver_->process_finger_position(frame, allegro_hand_driver::kFinger1));
  ASSERT_TRUE(std::isnan(position[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint1]));

  ASSERT_TRUE(driver_->process_finger_position(frame, allegro_hand_driver::kFinger1));
  ASSERT_EQ(position[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint1], 1.0);
  ASSERT_EQ(position[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint2], 2.0);
  ASSERT_EQ(position[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint3], 3.0);
  ASSERT_EQ(position[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint4], 4.0);
}

void AllegroHandDriverTest::test_process_finger_temperature()
{
  can_frame frame{};

  EXPECT_CALL(
    *protocol_mock_,
    parse_finger_temperature(_, _, _, _, _))
  .Times(2).
  WillOnce(Return(false)).
  WillOnce(
    DoAll(
      SetArgReferee<1>(1.0),
      SetArgReferee<2>(2.0),
      SetArgReferee<3>(3.0),
      SetArgReferee<4>(4.0),
      Return(true)));

  const auto & temperature = driver_->hand_temperature_states();

  ASSERT_TRUE(std::isnan(temperature[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint1]));
  ASSERT_FALSE(driver_->process_finger_temperature(frame, allegro_hand_driver::kFinger1));
  ASSERT_TRUE(std::isnan(temperature[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint1]));

  ASSERT_TRUE(driver_->process_finger_temperature(frame, allegro_hand_driver::kFinger1));
  ASSERT_EQ(temperature[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint1], 1.0);
  ASSERT_EQ(temperature[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint2], 2.0);
  ASSERT_EQ(temperature[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint3], 3.0);
  ASSERT_EQ(temperature[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint4], 4.0);
}

void AllegroHandDriverTest::test_process_status()
{
  can_frame frame{};

  EXPECT_CALL(
    *protocol_mock_,
    parse_status(_, _))
  .Times(2).
  WillOnce(Return(false)).
  WillOnce(
    DoAll(
      SetArgReferee<1>(0xFF),
      Return(true)));

  ASSERT_FALSE(driver_->is_fault_.has_value());
  ASSERT_FALSE(driver_->process_status(frame));
  ASSERT_FALSE(driver_->is_fault_.has_value());

  ASSERT_TRUE(driver_->process_status(frame));
  ASSERT_TRUE(driver_->is_fault_.value());
  ASSERT_TRUE(driver_->servo_status_);
}

void AllegroHandDriverTest::test_update_information()
{
  EXPECT_CALL(*protocol_mock_, create_information_request(_, _)).Times(2);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(2);

  // first time, always requests
  driver_->update_information();

  // loop till the counter is reset
  while (driver_->information_counter_ > 0) {
    driver_->update_information();
  }

  // trigger request
  driver_->update_information();
}

void AllegroHandDriverTest::test_update_serial_number()
{
  EXPECT_CALL(*protocol_mock_, create_serial_number_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->update_serial_number();

  // after serial is obtained, it won't request again
  driver_->serial_number_ = "1234";
  driver_->update_serial_number();
}

void AllegroHandDriverTest::test_update_ready()
{
  ASSERT_FALSE(driver_->is_ready());

  driver_->update_ready();
  ASSERT_FALSE(driver_->is_ready());

  driver_->hardware_version_ = "4.1";

  driver_->update_ready();
  ASSERT_FALSE(driver_->is_ready());

  driver_->is_fault_ = false;

  driver_->update_ready();
  ASSERT_FALSE(driver_->is_ready());

  driver_->hand_position_status_[allegro_hand_driver::kFinger1][allegro_hand_driver::kJoint1] = 0.0;


  driver_->update_ready();
  ASSERT_FALSE(driver_->is_ready());

  driver_->hand_position_status_[allegro_hand_driver::kFinger2][allegro_hand_driver::kJoint1] = 0.0;

  driver_->update_ready();
  ASSERT_FALSE(driver_->is_ready());

  driver_->hand_position_status_[allegro_hand_driver::kFinger3][allegro_hand_driver::kJoint1] = 0.0;

  driver_->update_ready();
  ASSERT_FALSE(driver_->is_ready());

  driver_->hand_position_status_[allegro_hand_driver::kFinger4][allegro_hand_driver::kJoint1] = 0.0;

  // all requirements met
  driver_->update_ready();
  ASSERT_TRUE(driver_->is_ready());
}

void AllegroHandDriverTest::test_request_servo_on()
{
  EXPECT_CALL(*protocol_mock_, create_servo_on_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->request_servo_on();
}

void AllegroHandDriverTest::test_request_servo_off()
{
  EXPECT_CALL(*protocol_mock_, create_servo_off_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->request_servo_off();
}

void AllegroHandDriverTest::test_request_information()
{
  EXPECT_CALL(*protocol_mock_, create_information_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->waiting_for_response_ = false;

  driver_->request_information();
  ASSERT_TRUE(driver_->waiting_for_response_);
}

void AllegroHandDriverTest::test_request_serial_number()
{
  EXPECT_CALL(*protocol_mock_, create_serial_number_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->request_serial_number();
}

void AllegroHandDriverTest::test_request_periodic_read()
{
  EXPECT_CALL(*protocol_mock_, create_periodic_read_request(_, _, _, _, _, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->request_periodic_read();
}

void AllegroHandDriverTest::test_request_status()
{
  EXPECT_CALL(*protocol_mock_, create_status_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->request_status();
}

void AllegroHandDriverTest::test_process_servo_command_no_command()
{
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(0);

  driver_->servo_command_.reset();
  driver_->process_servo_command();

  // not even after device is responsive
  driver_->is_responsive_ = true;
  driver_->process_servo_command();
}

void AllegroHandDriverTest::test_process_servo_command_servo_on()
{
  EXPECT_CALL(*protocol_mock_, create_servo_on_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->is_responsive_ = true;
  driver_->is_ready_ = true;

  ASSERT_TRUE(driver_->set_servo_on());
  driver_->process_servo_command();
}

void AllegroHandDriverTest::test_process_servo_command_servo_on_clear_faults()
{
  EXPECT_CALL(*protocol_mock_, create_servo_on_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->is_responsive_ = true;
  driver_->is_ready_ = false;
  driver_->is_fault_ = true;

  ASSERT_TRUE(driver_->set_servo_on());
  driver_->process_servo_command();
}

void AllegroHandDriverTest::test_process_servo_command_servo_off()
{
  EXPECT_CALL(*protocol_mock_, create_servo_off_request(_, _)).Times(1);
  EXPECT_CALL(*io_mock_, write_frame(_)).Times(1);

  driver_->is_responsive_ = true;

  ASSERT_TRUE(driver_->set_servo_off());
  driver_->process_servo_command();
}

void AllegroHandDriverTest::test_check_response_no_response_yet()
{
  // no changes while we wait for response
  ASSERT_FALSE(driver_->is_responsive_.has_value());
  driver_->check_response();
  ASSERT_FALSE(driver_->is_responsive_.has_value());
}

void AllegroHandDriverTest::test_check_response_no_heartbeat()
{
  driver_->waiting_for_response_ = true;
  driver_->periodic_data_set_ = true;
  driver_->check_response();

  // heartbeat not set yet, device is then unresponsive
  ASSERT_TRUE(driver_->is_responsive_.has_value());
  ASSERT_FALSE(driver_->is_responsive_.value());
  ASSERT_FALSE(driver_->periodic_data_set_);
}

void AllegroHandDriverTest::test_check_response_heartbeat()
{
  driver_->servo_command_.reset();

  driver_->waiting_for_response_ = true;
  driver_->heartbeat_ = allegro_hand_driver::clock::now();
  driver_->check_response();

  // heartbeat set, device is responsive
  ASSERT_TRUE(driver_->is_responsive_.has_value());
  ASSERT_TRUE(driver_->is_responsive_.value());

  // no servo on request
  ASSERT_FALSE(driver_->servo_command_.has_value());
}

void AllegroHandDriverTest::test_check_response_old_heartbeat()
{
  driver_->waiting_for_response_ = true;
  driver_->heartbeat_ = allegro_hand_driver::clock::now() - std::chrono::seconds(60);
  driver_->periodic_data_set_ = true;
  driver_->check_response();

  // heartbeat set, but old, device is then unresponsive
  ASSERT_TRUE(driver_->is_responsive_.has_value());
  ASSERT_FALSE(driver_->is_responsive_.value());
  ASSERT_FALSE(driver_->periodic_data_set_);
}

void AllegroHandDriverTest::test_check_response_recover_after_no_responose()
{
  driver_->servo_command_.reset();

  driver_->waiting_for_response_ = true;
  driver_->heartbeat_ = allegro_hand_driver::clock::now() - std::chrono::seconds(60);
  driver_->check_response();

  // heartbeat set, but old, device is then unresponsive
  ASSERT_TRUE(driver_->is_responsive_.has_value());
  ASSERT_FALSE(driver_->is_responsive_.value());

  driver_->heartbeat_ = allegro_hand_driver::clock::now();
  driver_->check_response();

  // new hearbeat received, device is now responsive
  ASSERT_TRUE(driver_->is_responsive_.has_value());
  ASSERT_TRUE(driver_->is_responsive_.value());

  // servo on request
  ASSERT_TRUE(driver_->servo_command_.has_value());
  ASSERT_TRUE(driver_->servo_command_.value());
}

TEST_F(AllegroHandDriverTest, test_configure)
{
  test_configure();
}

TEST_F(AllegroHandDriverTest, test_cleanup)
{
  test_cleanup();
}

TEST_F(AllegroHandDriverTest, test_can_interface_name)
{
  test_can_interface_name();
}

TEST_F(AllegroHandDriverTest, test_set_servo_on)
{
  test_set_servo_on();
}

TEST_F(AllegroHandDriverTest, test_set_servo_off)
{
  test_set_servo_off();
}

TEST_F(AllegroHandDriverTest, test_servo_status)
{
  test_servo_status();
}

TEST_F(AllegroHandDriverTest, test_is_ready)
{
  test_is_ready();
}

TEST_F(AllegroHandDriverTest, test_hand_position_status)
{
  test_hand_position_status();
}

TEST_F(AllegroHandDriverTest, test_hand_temperature_states)
{
  test_hand_temperature_states();
}

TEST_F(AllegroHandDriverTest, test_hand_torque_commands)
{
  test_hand_torque_commands();
}

TEST_F(AllegroHandDriverTest, test_hand_position_commands)
{
  test_hand_position_commands();
}

TEST_F(AllegroHandDriverTest, test_init_joint_data)
{
  test_init_joint_data();
}

TEST_F(AllegroHandDriverTest, test_process_frames)
{
  test_process_frames();
}

TEST_F(AllegroHandDriverTest, test_process_frame)
{
  test_process_frame();
}

TEST_F(AllegroHandDriverTest, test_process_information)
{
  test_process_information();
}

TEST_F(AllegroHandDriverTest, test_process_information_unsupported_version)
{
  test_process_information_unsupported_version();
}

TEST_F(AllegroHandDriverTest, test_process_serial_number)
{
  test_process_serial_number();
}

TEST_F(AllegroHandDriverTest, test_process_finger_position)
{
  test_process_finger_position();
}

TEST_F(AllegroHandDriverTest, test_process_finger_temperature)
{
  test_process_finger_temperature();
}

TEST_F(AllegroHandDriverTest, test_process_status)
{
  test_process_status();
}

TEST_F(AllegroHandDriverTest, test_update_information)
{
  test_update_information();
}

TEST_F(AllegroHandDriverTest, test_update_serial_number)
{
  test_update_serial_number();
}

TEST_F(AllegroHandDriverTest, test_update_ready)
{
  test_update_ready();
}

TEST_F(AllegroHandDriverTest, test_request_servo_on)
{
  test_request_servo_on();
}

TEST_F(AllegroHandDriverTest, test_request_servo_off)
{
  test_request_servo_off();
}

TEST_F(AllegroHandDriverTest, test_request_information)
{
  test_request_information();
}

TEST_F(AllegroHandDriverTest, test_request_serial_number)
{
  test_request_serial_number();
}

TEST_F(AllegroHandDriverTest, test_request_periodic_read)
{
  test_request_periodic_read();
}

TEST_F(AllegroHandDriverTest, test_request_status)
{
  test_request_status();
}

TEST_F(AllegroHandDriverTest, test_process_servo_command_no_command)
{
  test_process_servo_command_no_command();
}

TEST_F(AllegroHandDriverTest, test_process_servo_command_servo_on)
{
  test_process_servo_command_servo_on();
}

TEST_F(AllegroHandDriverTest, test_process_servo_command_servo_on_clear_faults)
{
  test_process_servo_command_servo_on_clear_faults();
}

TEST_F(AllegroHandDriverTest, test_process_servo_command_servo_off)
{
  test_process_servo_command_servo_off();
}

TEST_F(AllegroHandDriverTest, test_check_response_no_response_yet)
{
  test_check_response_no_response_yet();
}

TEST_F(AllegroHandDriverTest, test_check_response_no_heartbeat)
{
  test_check_response_no_heartbeat();
}

TEST_F(AllegroHandDriverTest, test_check_response_heartbeat)
{
  test_check_response_heartbeat();
}

TEST_F(AllegroHandDriverTest, test_check_response_old_heartbeat)
{
  test_check_response_old_heartbeat();
}

TEST_F(AllegroHandDriverTest, test_check_response_recover_after_no_responose)
{
  test_check_response_recover_after_no_responose();
}
