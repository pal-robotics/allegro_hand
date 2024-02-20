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

#include "allegro_hand_driver/allegro_hand_protocol.hpp"

#include <linux/can.h>

#include <cmath>
#include <cstdint>
#include <string>

/// @see Allegro Hand User's Manual v4.0

namespace allegro_hand_driver
{

/// @note this is the formula obtained from the documentation, however
/// it does not convert the data to radians properly
// constexpr auto to_angle_rad = (2.0 * M_PI) / (32767.0 * 330.0);

/// @note this is the formula obtained from the original Allegro Hand ROS v4 github repository
/// @see https://github.com/simlabrobotics/allegro_hand_ros_v4/blob/
/// b19b18ea130c4fbe343f2c178eec6cb55186a4ac/src/allegro_hand_driver/src/AllegroHandDrv.cpp#L336
constexpr auto to_angle_rad = (M_PI * 333.3) / (65536.0 * 180.0);

namespace
{
uint32_t create_can_id(uint16_t message_id, uint8_t device_id, bool is_remote = false)
{
  return (message_id | (device_id & kDeviceIdMask)) | (is_remote ? CAN_RTR_FLAG : 0);
}

}  // namespace

void create_servo_on_request(can_frame & frame, uint8_t device_id)
{
  frame.can_id = create_can_id(kServoOn, device_id);
  frame.len = 0;
}

void create_servo_off_request(can_frame & frame, uint8_t device_id)
{
  frame.can_id = create_can_id(kServoOff, device_id);
  frame.len = 0;
}

void create_set_position_finger_request(
  can_frame & frame, uint8_t device_id, uint8_t finger_index,
  double joint1, double joint2, double joint3, double joint4)
{
  frame.can_id = create_can_id(kSetPositionFinger1 + (finger_index << kMessageIdShift), device_id);
  frame.len = 8;

  *reinterpret_cast<int16_t *>(&frame.data[0]) = joint1 / to_angle_rad;
  *reinterpret_cast<int16_t *>(&frame.data[2]) = joint2 / to_angle_rad;
  *reinterpret_cast<int16_t *>(&frame.data[4]) = joint3 / to_angle_rad;
  *reinterpret_cast<int16_t *>(&frame.data[6]) = joint4 / to_angle_rad;
}

void create_periodic_read_request(
  can_frame & frame, uint8_t device_id, uint16_t position_period,
  uint16_t imu_period, uint16_t temperature_period, uint16_t status_period)
{
  frame.can_id = create_can_id(kSetPeriodicRead, device_id);
  frame.len = 8;
  *reinterpret_cast<uint16_t *>(&frame.data[0]) = position_period;
  *reinterpret_cast<uint16_t *>(&frame.data[2]) = imu_period;
  *reinterpret_cast<uint16_t *>(&frame.data[4]) = temperature_period;

  /// @bug status is not being reported, was also not included in the original
  /// implementation even though is present in the documentation
  *reinterpret_cast<uint16_t *>(&frame.data[6]) = status_period;
}

void create_information_request(can_frame & frame, uint8_t device_id)
{
  /// @note per documentation, this is a remote frame
  frame.can_id = create_can_id(kInformation, device_id, true);
  frame.len = 0;
}

void create_serial_number_request(can_frame & frame, uint8_t device_id)
{
  /// @note per documentation, this is a remote frame
  frame.can_id = create_can_id(kSerial, device_id, true);
  frame.len = 0;
}

void create_status_request(can_frame & frame, uint8_t device_id)
{
  /// @note per documentation, this is a remote frame
  frame.can_id = create_can_id(kStatus, device_id, true);
  frame.len = 0;
}

void parse_information(
  const can_frame & frame, uint16_t & hardware_version, uint16_t & firmware_version,
  uint8_t & hand_side, uint8_t & temperature, uint8_t & status)
{
  hardware_version = *reinterpret_cast<const uint16_t *>(&frame.data[0]);
  firmware_version = *reinterpret_cast<const uint16_t *>(&frame.data[2]);
  hand_side = frame.data[4];
  temperature = frame.data[5];
  status = frame.data[6];
}

bool get_servo_status(uint8_t status)
{
  return status & kStatusServo;
}

void parse_serial_number(const can_frame & frame, std::string & serial_number)
{
  serial_number = std::string(reinterpret_cast<const char *>(frame.data), frame.len);
}

void parse_finger_position(
  const can_frame & frame, double & joint1, double & joint2, double & joint3, double & joint4)
{
  /// @todo add a check for the frame length

  joint1 = *reinterpret_cast<const int16_t *>(&frame.data[0]) * to_angle_rad;
  joint2 = *reinterpret_cast<const int16_t *>(&frame.data[2]) * to_angle_rad;
  joint3 = *reinterpret_cast<const int16_t *>(&frame.data[4]) * to_angle_rad;
  joint4 = *reinterpret_cast<const int16_t *>(&frame.data[6]) * to_angle_rad;
}

void parse_status(const can_frame & frame, uint8_t & status)
{
  status = frame.data[0];
}

}  // namespace allegro_hand_driver
