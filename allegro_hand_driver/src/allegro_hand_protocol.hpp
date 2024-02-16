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

#ifndef ALLEGRO_HAND_PROTOCOL_HPP_
#define ALLEGRO_HAND_PROTOCOL_HPP_

#include <linux/can.h>

#include <cstdint>
#include <string>

/// @see Allegro Hand User's Manual v4.0

namespace allegro_hand_driver
{

enum ArbitrationIdentifier : uint16_t
{
  kMessageIdMask = 0xFFFC,
  kDeviceIdMask = 0x0003,

  kMessageIdShift = 2
};

// applying shift to the message id so we don't have to when working with frames
enum MessageId : uint16_t
{
  kServoOn = 0x40 << kMessageIdShift,
  kServoOff = 0x41 << kMessageIdShift,
  kSetTorqueFinger1 = 0x60 << kMessageIdShift,
  kSetTorqueFinger2 = 0x61 << kMessageIdShift,
  kSetTorqueFinger3 = 0x62 << kMessageIdShift,
  kSetTorqueFinger4 = 0x63 << kMessageIdShift,
  kSetPositionFinger1 = 0xE0 << kMessageIdShift,
  kSetPositionFinger2 = 0xE1 << kMessageIdShift,
  kSetPositionFinger3 = 0xE2 << kMessageIdShift,
  kSetPositionFinger4 = 0xE3 << kMessageIdShift,
  kSetPeriodicRead = 0x81 << kMessageIdShift,
  kConfig = 0x68 << kMessageIdShift,
  kInformation = 0x80 << kMessageIdShift,
  kSerial = 0x88 << kMessageIdShift,
  kPositionFinger1 = 0x20 << kMessageIdShift,
  kPositionFinger2 = 0x21 << kMessageIdShift,
  kPositionFinger3 = 0x22 << kMessageIdShift,
  kPositionFinger4 = 0x23 << kMessageIdShift,
  kImuData = 0x30 << kMessageIdShift,
  kTemperatureFinger1 = 0x38 << kMessageIdShift,
  kTemperatureFinger2 = 0x39 << kMessageIdShift,
  kTemperatureFinger3 = 0x3A << kMessageIdShift,
  kTemperatureFinger4 = 0x3B << kMessageIdShift,
  kStatus = 0x10 << kMessageIdShift
};

void create_information_request(can_frame & frame, uint8_t device_id)
{
  /// @note this is a remote frame
  frame.can_id = CAN_RTR_FLAG | kInformation | (device_id & kDeviceIdMask);
  frame.len = 0;
}

void create_serial_number_request(can_frame & frame, uint8_t device_id)
{
  /// @note this is a remote frame
  frame.can_id = CAN_RTR_FLAG | kSerial | (device_id & kDeviceIdMask);
  frame.len = 0;
}

void parse_information(
  const can_frame & frame, uint16_t & hardware_version,
  uint16_t & firmware_version, uint8_t & hand_side, uint8_t & temperature)
{
  hardware_version = *reinterpret_cast<const uint16_t *>(&frame.data[0]);
  firmware_version = *reinterpret_cast<const uint16_t *>(&frame.data[2]);
  hand_side = frame.data[4];
  temperature = frame.data[5];

  /// @todo add status byte parsing?
}

void parse_serial_number(const can_frame & frame, std::string & serial_number)
{
  serial_number = std::string(reinterpret_cast<const char *>(frame.data), frame.len);
}

}  // namespace allegro_hand_driver

#endif  // ALLEGRO_HAND_PROTOCOL_HPP_
