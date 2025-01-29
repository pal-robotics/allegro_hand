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

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

/// @see Allegro Hand User's Manual v4.0
/// @see Allegro Hand ROS github repository: https://github.com/simlabrobotics/allegro_hand_ros_v4/

namespace allegro_hand_driver
{

/// @note these are the constants obtained from the original Allegro Hand ROS v4 github repository
/// for the Allegro Hand version 4
constexpr auto kTauCov = 1200.0;

constexpr auto kPmwLimitRoll = 250.0 * 1.5;
constexpr auto kPmwLimitNear = 450.0 * 1.5;
constexpr auto kPmwLimitMiddle = 300.0 * 1.5;
constexpr auto kPmwLimitFar = 190.0 * 1.5;

constexpr auto kPmwLimitThumbRoll = 350.0 * 1.5;
constexpr auto kPmwLimitThumbNear = 270.0 * 1.5;
constexpr auto kPmwLimitThumbMiddle = 180.0 * 1.5;
constexpr auto kPmwLimitThumbFar = 180.0 * 1.5;

constexpr std::array<double, kTotalDegreesOfFreedom> kPmwLimits{{
  kPmwLimitRoll, kPmwLimitNear, kPmwLimitMiddle, kPmwLimitFar,
  kPmwLimitRoll, kPmwLimitNear, kPmwLimitMiddle, kPmwLimitFar,
  kPmwLimitRoll, kPmwLimitNear, kPmwLimitMiddle, kPmwLimitFar,
  kPmwLimitThumbRoll, kPmwLimitThumbNear, kPmwLimitThumbMiddle, kPmwLimitThumbFar}};

/// @note this is the formula obtained from the documentation, however
/// it does not convert the data to radians properly
// constexpr auto to_angle_rad = (2.0 * M_PI) / (32767.0 * 330.0);

/// @note this is the formula obtained from the original Allegro Hand ROS v4 github repository
constexpr auto kToAngleRad = (M_PI * 333.3) / (65536.0 * 180.0);
constexpr auto kFromAngleRad = 1.0 / kToAngleRad;

namespace
{
uint32_t create_can_id(uint16_t message_id, uint8_t device_id, bool is_remote = false)
{
  return (message_id | (device_id & kDeviceIdMask)) | (is_remote ? CAN_RTR_FLAG : 0);
}

double pmw_limit(uint8_t finger_index, uint8_t joint_index)
{
  return kPmwLimits[finger_index * kNumJoints + joint_index];
}

}  // namespace

void AllegroHandProtocol::create_servo_on_request(can_frame & frame, uint8_t device_id)
{
  frame.can_id = create_can_id(kServoOn, device_id);
  frame.len = 0;
}

void AllegroHandProtocol::create_servo_off_request(can_frame & frame, uint8_t device_id)
{
  frame.can_id = create_can_id(kServoOff, device_id);
  frame.len = 0;
}

void AllegroHandProtocol::create_set_torque_finger_request(
  can_frame & frame, uint8_t device_id, uint8_t finger_index,
  double joint1, double joint2, double joint3, double joint4)
{
  frame.can_id = create_can_id(kSetTorqueFinger1 + (finger_index << kMessageIdShift), device_id);
  frame.len = kSetTorqueFingerLength;

  const auto joint1_limit = pmw_limit(finger_index, kJoint1);
  const auto joint2_limit = pmw_limit(finger_index, kJoint2);
  const auto joint3_limit = pmw_limit(finger_index, kJoint3);
  const auto joint4_limit = pmw_limit(finger_index, kJoint4);

  const auto joint1_value = std::clamp(joint1 * kTauCov, -joint1_limit, joint1_limit);
  const auto joint2_value = std::clamp(joint2 * kTauCov, -joint2_limit, joint2_limit);
  const auto joint3_value = std::clamp(joint3 * kTauCov, -joint3_limit, joint3_limit);
  const auto joint4_value = std::clamp(joint4 * kTauCov, -joint4_limit, joint4_limit);

  *reinterpret_cast<int16_t *>(&frame.data[0]) = joint1_value;
  *reinterpret_cast<int16_t *>(&frame.data[2]) = joint2_value;
  *reinterpret_cast<int16_t *>(&frame.data[4]) = joint3_value;
  *reinterpret_cast<int16_t *>(&frame.data[6]) = joint4_value;
}

void AllegroHandProtocol::create_set_position_finger_request(
  can_frame & frame, uint8_t device_id, uint8_t finger_index,
  double joint1, double joint2, double joint3, double joint4)
{
  frame.can_id = create_can_id(kSetPositionFinger1 + (finger_index << kMessageIdShift), device_id);
  frame.len = kSetPositionFingerLength;

  *reinterpret_cast<int16_t *>(&frame.data[0]) = static_cast<int16_t>(joint1 * kFromAngleRad);
  *reinterpret_cast<int16_t *>(&frame.data[2]) = static_cast<int16_t>(joint2 * kFromAngleRad);
  *reinterpret_cast<int16_t *>(&frame.data[4]) = static_cast<int16_t>(joint3 * kFromAngleRad);
  *reinterpret_cast<int16_t *>(&frame.data[6]) = static_cast<int16_t>(joint4 * kFromAngleRad);
}

void AllegroHandProtocol::create_periodic_read_request(
  can_frame & frame, uint8_t device_id, uint16_t position_period,
  uint16_t imu_period, uint16_t temperature_period, uint16_t status_period)
{
  frame.can_id = create_can_id(kSetPeriodicRead, device_id);
  frame.len = kPeriodicReadLength;
  *reinterpret_cast<uint16_t *>(&frame.data[0]) = position_period;
  *reinterpret_cast<uint16_t *>(&frame.data[2]) = imu_period;
  *reinterpret_cast<uint16_t *>(&frame.data[4]) = temperature_period;

  /// @bug status is not being reported, was also not included in the original
  /// implementation even though is present in the documentation
  *reinterpret_cast<uint16_t *>(&frame.data[6]) = status_period;
}

void AllegroHandProtocol::create_information_request(can_frame & frame, uint8_t device_id)
{
  /// @note per documentation, this is a remote frame
  frame.can_id = create_can_id(kInformation, device_id, true);

  // remote frame, so no data
  frame.len = 0;
}

void AllegroHandProtocol::create_serial_number_request(can_frame & frame, uint8_t device_id)
{
  /// @note per documentation, this is a remote frame
  frame.can_id = create_can_id(kSerial, device_id, true);

  // remote frame, so no data
  frame.len = 0;
}

void AllegroHandProtocol::create_status_request(can_frame & frame, uint8_t device_id)
{
  /// @note per documentation, this is a remote frame
  frame.can_id = create_can_id(kStatus, device_id, true);

  // remote frame, so no data
  frame.len = 0;
}

bool AllegroHandProtocol::parse_information(
  const can_frame & frame, uint16_t & hardware_version, uint16_t & firmware_version,
  uint8_t & hand_side, uint8_t & temperature, uint8_t & status)
{
  const auto message_id = frame.can_id & kMessageIdMask;
  if (message_id != kInformation || frame.len != kInformationLength) {
    return false;
  }

  hardware_version = *reinterpret_cast<const uint16_t *>(&frame.data[0]);
  firmware_version = *reinterpret_cast<const uint16_t *>(&frame.data[2]);
  hand_side = frame.data[4];
  temperature = frame.data[5];
  status = frame.data[6];

  return true;
}

bool AllegroHandProtocol::parse_serial_number(const can_frame & frame, std::string & serial_number)
{
  const auto message_id = frame.can_id & kMessageIdMask;
  if (message_id != kSerial || frame.len != kSerialLength) {
    return false;
  }

  serial_number = std::string(reinterpret_cast<const char *>(frame.data), frame.len);

  return true;
}

bool AllegroHandProtocol::parse_finger_position(
  const can_frame & frame, double & joint1, double & joint2, double & joint3, double & joint4)
{
  const auto message_id = frame.can_id & kMessageIdMask;
  if (message_id < kPositionFinger1 || message_id > kPositionFinger4 ||
    frame.len != kSetPositionFingerLength)
  {
    return false;
  }

  joint1 = *reinterpret_cast<const int16_t *>(&frame.data[0]) * kToAngleRad;
  joint2 = *reinterpret_cast<const int16_t *>(&frame.data[2]) * kToAngleRad;
  joint3 = *reinterpret_cast<const int16_t *>(&frame.data[4]) * kToAngleRad;
  joint4 = *reinterpret_cast<const int16_t *>(&frame.data[6]) * kToAngleRad;

  return true;
}

bool AllegroHandProtocol::parse_finger_temperature(
  const can_frame & frame, double & joint1, double & joint2, double & joint3, double & joint4)
{
  const auto message_id = frame.can_id & kMessageIdMask;
  if (message_id < kTemperatureFinger1 || message_id > kTemperatureFinger4 ||
    frame.len != kTemperatureLength)
  {
    return false;
  }

  joint1 = static_cast<int8_t>(frame.data[0]);
  joint2 = static_cast<int8_t>(frame.data[1]);
  joint3 = static_cast<int8_t>(frame.data[2]);
  joint4 = static_cast<int8_t>(frame.data[3]);

  return true;
}

bool AllegroHandProtocol::parse_status(const can_frame & frame, uint8_t & status)
{
  const auto message_id = frame.can_id & kMessageIdMask;
  if (message_id != kStatus || frame.len != kStatusLength) {
    return false;
  }

  status = frame.data[0];

  return true;
}

}  // namespace allegro_hand_driver
