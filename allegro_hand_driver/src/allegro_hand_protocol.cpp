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

#include "allegro_hand_protocol.hpp"

#include <linux/can.h>

#include <cstdint>
#include <string>

/// @see Allegro Hand User's Manual v4.0

namespace allegro_hand_driver
{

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

void create_periodic_read_request(
  can_frame & frame, uint8_t device_id, uint16_t position_period,
  uint16_t imu_period, uint16_t temperature_period, uint16_t status_period)
{
  frame.can_id = kSetPeriodicRead | (device_id & kDeviceIdMask);
  frame.len = 8;
  *reinterpret_cast<uint16_t *>(&frame.data[0]) = position_period;
  *reinterpret_cast<uint16_t *>(&frame.data[2]) = imu_period;
  *reinterpret_cast<uint16_t *>(&frame.data[4]) = temperature_period;
  *reinterpret_cast<uint16_t *>(&frame.data[6]) = status_period;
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
