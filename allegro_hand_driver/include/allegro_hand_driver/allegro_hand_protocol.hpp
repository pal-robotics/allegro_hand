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

#ifndef ALLEGRO_HAND_DRIVER__ALLEGRO_HAND_PROTOCOL_HPP_
#define ALLEGRO_HAND_DRIVER__ALLEGRO_HAND_PROTOCOL_HPP_

#include <linux/can.h>

#include <cstdint>
#include <string>

/// @see Allegro Hand User's Manual v4.0
/// @see Allegro Hand ROS github repository: https://github.com/simlabrobotics/allegro_hand_ros_v4/

namespace allegro_hand_driver
{

enum HandParameters : uint8_t
{
  kNumJoints = 4u,
  kNumFingers = 4u,

  kJoint1 = 0u,
  kJoint2 = 1u,
  kJoint3 = 2u,
  kJoint4 = 3u,

  kFinger1 = 0u,
  kFinger2 = 1u,
  kFinger3 = 2u,
  kFinger4 = 3u,

  kTotalDegreesOfFreedom = kNumJoints * kNumFingers,

  kJointRoll = kJoint1,
  kJointNear = kJoint2,
  kJointMiddle = kJoint3,
  kJointFar = kJoint4,

  kFingerIndex = kFinger1,
  kFingerMiddle = kFinger2,
  kFingerRing = kFinger3,
  kFingerThumb = kFinger4
};

enum ArbitrationIdentifier : uint16_t
{
  kMessageIdMask = 0xFFFC,
  kDeviceIdMask = 0x0003,

  kMessageIdShift = 2u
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

enum MessageLength : uint8_t
{
  kSetTorqueFingerLength = 8u,
  kSetPositionFingerLength = 8u,
  kPeriodicReadLength = 8u,
  kConfigLength = 8u,
  kInformationLength = 7u,
  kSerialLength = 8u,
  kPositionLength = 8u,
  kImuDataLength = 8u,
  kTemperatureLength = 4u,
  kStatusLength = 1u
};

enum StatusBits : uint8_t
{
  kStatusServo = 0x01,

  kFaultMask = 0x1E
};

enum Faults : uint8_t
{
  kJointsTemperatureFault = 0x02,
  kJointsTemperatureThrottle = 0x04,
  kJointsCommunicationTimeout = 0x08,
  kPalmTemperatureFault = 0x10
};

class AllegroHandProtocolInterface
{
public:
  AllegroHandProtocolInterface() = default;
  virtual ~AllegroHandProtocolInterface() = default;

  virtual void create_servo_on_request(can_frame & frame, uint8_t device_id) = 0;

  virtual void create_servo_off_request(can_frame & frame, uint8_t device_id) = 0;

  virtual void create_set_torque_finger_request(
    can_frame & frame, uint8_t device_id, uint8_t finger_index,
    double joint1, double joint2, double joint3, double joint4) = 0;

  virtual void create_set_position_finger_request(
    can_frame & frame, uint8_t device_id, uint8_t finger_index,
    double joint1, double joint2, double joint3, double joint4) = 0;

  virtual void create_periodic_read_request(
    can_frame & frame, uint8_t device_id, uint16_t position_period,
    uint16_t imu_period, uint16_t temperature_period, uint16_t status_period) = 0;

  virtual void create_information_request(can_frame & frame, uint8_t device_id) = 0;

  virtual void create_serial_number_request(can_frame & frame, uint8_t device_id) = 0;

  virtual void create_status_request(can_frame & frame, uint8_t device_id) = 0;

  virtual bool parse_information(
    const can_frame & frame, uint16_t & hardware_version, uint16_t & firmware_version,
    uint8_t & hand_side, uint8_t & temperature, uint8_t & status) = 0;

  virtual bool parse_serial_number(const can_frame & frame, std::string & serial_number) = 0;

  virtual bool parse_finger_position(
    const can_frame & frame, double & joint1, double & joint2, double & joint3,
    double & joint4) = 0;

  virtual bool parse_finger_temperature(
    const can_frame & frame, double & joint1, double & joint2, double & joint3,
    double & joint4) = 0;

  virtual bool parse_status(const can_frame & frame, uint8_t & status) = 0;
};

class AllegroHandProtocol : public AllegroHandProtocolInterface
{
public:
  AllegroHandProtocol() = default;
  ~AllegroHandProtocol() = default;

  void create_servo_on_request(can_frame & frame, uint8_t device_id) override;

  void create_servo_off_request(can_frame & frame, uint8_t device_id) override;

  void create_set_torque_finger_request(
    can_frame & frame, uint8_t device_id, uint8_t finger_index,
    double joint1, double joint2, double joint3, double joint4) override;

  void create_set_position_finger_request(
    can_frame & frame, uint8_t device_id, uint8_t finger_index,
    double joint1, double joint2, double joint3, double joint4) override;

  void create_periodic_read_request(
    can_frame & frame, uint8_t device_id, uint16_t position_period,
    uint16_t imu_period, uint16_t temperature_period, uint16_t status_period) override;

  void create_information_request(can_frame & frame, uint8_t device_id) override;

  void create_serial_number_request(can_frame & frame, uint8_t device_id) override;

  /// @bug hand does not seem to respond to this request
  void create_status_request(can_frame & frame, uint8_t device_id) override;

  bool parse_information(
    const can_frame & frame, uint16_t & hardware_version, uint16_t & firmware_version,
    uint8_t & hand_side, uint8_t & temperature, uint8_t & status) override;

  bool parse_serial_number(const can_frame & frame, std::string & serial_number) override;

  bool parse_finger_position(
    const can_frame & frame, double & joint1, double & joint2, double & joint3,
    double & joint4) override;

  bool parse_finger_temperature(
    const can_frame & frame, double & joint1, double & joint2, double & joint3,
    double & joint4) override;

  bool parse_status(const can_frame & frame, uint8_t & status) override;
};

}  // namespace allegro_hand_driver

#endif  // ALLEGRO_HAND_DRIVER__ALLEGRO_HAND_PROTOCOL_HPP_
