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

#include <array>

#include "gmock/gmock.h"

#include "gtest/gtest.h"

#include "allegro_hand_driver/allegro_hand_protocol.hpp"

constexpr auto kDeviceId = 3u;

using ::testing::ElementsAreArray;

TEST(TestAllegroHandProtocol, test_create_servo_on_request)
{
  can_frame frame;

  allegro_hand_driver::create_servo_on_request(frame, kDeviceId);

  const auto message_id = frame.can_id & allegro_hand_driver::kMessageIdMask;
  const auto device_id = frame.can_id & allegro_hand_driver::kDeviceIdMask;

  ASSERT_EQ(message_id, allegro_hand_driver::kServoOn);
  ASSERT_EQ(device_id, kDeviceId);
  ASSERT_EQ(frame.len, 0u);
}

TEST(TestAllegroHandProtocol, test_create_servo_off_request)
{
  can_frame frame;

  allegro_hand_driver::create_servo_off_request(frame, kDeviceId);

  const auto message_id = frame.can_id & allegro_hand_driver::kMessageIdMask;
  const auto device_id = frame.can_id & allegro_hand_driver::kDeviceIdMask;

  ASSERT_EQ(message_id, allegro_hand_driver::kServoOff);
  ASSERT_EQ(device_id, kDeviceId);
  ASSERT_EQ(frame.len, 0u);
}

TEST(TestAllegroHandProtocol, test_create_set_position_finger_request)
{
  can_frame frame;

  const auto finger_index = allegro_hand_driver::kFinger2;
  const auto joint1 = 1.0, joint2 = 2.0, joint3 = 3.0, joint4 = 4.0;

  allegro_hand_driver::create_set_position_finger_request(
    frame, kDeviceId, finger_index, joint1, joint2,
    joint3, joint4);

  const auto message_id = frame.can_id & allegro_hand_driver::kMessageIdMask;
  const auto device_id = frame.can_id & allegro_hand_driver::kDeviceIdMask;

  ASSERT_EQ(message_id, allegro_hand_driver::kSetPositionFinger2);
  ASSERT_EQ(device_id, kDeviceId);
  ASSERT_EQ(frame.len, 8u);

  ASSERT_THAT(frame.data, ElementsAreArray({0x01, 0x2C, 0x03, 0x58, 0x05, 0x84, 0x07, 0xB0}));
}

TEST(TestAllegroHandProtocol, test_create_periodic_read_request)
{
  can_frame frame;
  const auto position_period = 1000u, imu_period = 1000u,
    temperature_period = 1000u, status_period = 1000u;

  allegro_hand_driver::create_periodic_read_request(
    frame, kDeviceId, position_period,
    imu_period, temperature_period, status_period);

  const auto message_id = frame.can_id & allegro_hand_driver::kMessageIdMask;
  const auto device_id = frame.can_id & allegro_hand_driver::kDeviceIdMask;

  ASSERT_EQ(message_id, allegro_hand_driver::kSetPeriodicRead);
  ASSERT_EQ(device_id, kDeviceId);
  ASSERT_EQ(frame.len, 8u);

  ASSERT_THAT(frame.data, ElementsAreArray({0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03}));
}

TEST(TestAllegroHandProtocol, test_create_information_request)
{
  can_frame frame;
  allegro_hand_driver::create_information_request(frame, kDeviceId);

  const auto message_id = frame.can_id & allegro_hand_driver::kMessageIdMask;
  const auto device_id = frame.can_id & allegro_hand_driver::kDeviceIdMask;
  const auto is_remote = frame.can_id & CAN_RTR_FLAG;

  ASSERT_EQ(message_id, allegro_hand_driver::kInformation);
  ASSERT_EQ(device_id, kDeviceId);
  ASSERT_TRUE(is_remote);
  ASSERT_EQ(frame.len, 0u);
}

TEST(TestAllegroHandProtocol, test_create_serial_number_request)
{
  can_frame frame;
  allegro_hand_driver::create_serial_number_request(frame, kDeviceId);

  const auto message_id = frame.can_id & allegro_hand_driver::kMessageIdMask;
  const auto device_id = frame.can_id & allegro_hand_driver::kDeviceIdMask;
  const auto is_remote = frame.can_id & CAN_RTR_FLAG;

  ASSERT_EQ(message_id, allegro_hand_driver::kSerial);
  ASSERT_EQ(device_id, kDeviceId);
  ASSERT_TRUE(is_remote);
  ASSERT_EQ(frame.len, 0u);
}

TEST(TestAllegroHandProtocol, test_create_status_request)
{
  can_frame frame;
  allegro_hand_driver::create_status_request(frame, kDeviceId);

  const auto message_id = frame.can_id & allegro_hand_driver::kMessageIdMask;
  const auto device_id = frame.can_id & allegro_hand_driver::kDeviceIdMask;
  const auto is_remote = frame.can_id & CAN_RTR_FLAG;

  ASSERT_EQ(message_id, allegro_hand_driver::kStatus);
  ASSERT_EQ(device_id, kDeviceId);
  ASSERT_TRUE(is_remote);
  ASSERT_EQ(frame.len, 0u);
}

TEST(TestAllegroHandProtocol, test_parse_information)
{
  can_frame frame;
  frame.can_id = allegro_hand_driver::kInformation | kDeviceId;
  frame.len = 7u;
  *reinterpret_cast<uint16_t *>(&frame.data[0]) = 0x1234;
  *reinterpret_cast<uint16_t *>(&frame.data[2]) = 0x5678;
  frame.data[4] = 0x01;
  frame.data[5] = 0x02;
  frame.data[6] = 0x03;

  uint16_t hardware_version, firmware_version;
  uint8_t hand_side, temperature, status;

  allegro_hand_driver::parse_information(
    frame, hardware_version, firmware_version, hand_side,
    temperature, status);

  ASSERT_EQ(hardware_version, 0x1234);
  ASSERT_EQ(firmware_version, 0x5678);
  ASSERT_EQ(hand_side, 0x01);
  ASSERT_EQ(temperature, 0x02);
  ASSERT_EQ(status, 0x03);
}

TEST(TestAllegroHandProtocol, test_parse_serial_number)
{
  can_frame frame;
  frame.can_id = allegro_hand_driver::kSerial | kDeviceId;
  frame.len = 8u;
  const std::array<uint8_t, 8> kSerial{{'1', '2', '3', '4', '5', '6', '7', '8'}};
  std::copy(kSerial.begin(), kSerial.end(), frame.data);

  std::string serial_number;
  allegro_hand_driver::parse_serial_number(frame, serial_number);

  ASSERT_EQ(serial_number, "12345678");
}

TEST(TestAllegroHandProtocol, test_parse_finger_position)
{
  can_frame frame;
  frame.can_id = allegro_hand_driver::kPositionFinger1 | kDeviceId;
  frame.len = 8u;
  *reinterpret_cast<int16_t *>(&frame.data[0]) = 0x1234;
  *reinterpret_cast<int16_t *>(&frame.data[2]) = 0x5678;
  *reinterpret_cast<int16_t *>(&frame.data[4]) = 0x4321;
  *reinterpret_cast<int16_t *>(&frame.data[6]) = 0x8765;

  double joint1, joint2, joint3, joint4;
  allegro_hand_driver::parse_finger_position(
    frame, joint1, joint2, joint3, joint4);

  ASSERT_NEAR(joint1, 0.413, 0.001);
  ASSERT_NEAR(joint2, 1.964, 0.001);
  ASSERT_NEAR(joint3, 1.525, 0.001);
  ASSERT_NEAR(joint4, -2.740, 0.001);
}

TEST(TestAllegroHandProtocol, test_parse_status)
{
  can_frame frame;
  frame.can_id = allegro_hand_driver::kStatus | kDeviceId;
  frame.len = 1u;
  frame.data[0] = 0x01;

  uint8_t status;
  allegro_hand_driver::parse_status(frame, status);

  ASSERT_EQ(status, 0x01);
}
