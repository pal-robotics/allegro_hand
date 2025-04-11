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

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include <linux/can.h>

#include <cmath>
#include <memory>
#include <iostream>

#include "allegro_hand_driver/allegro_hand_protocol.hpp"
#include "allegro_hand_driver/can_socket.hpp"

#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"

namespace allegro_hand_driver
{

constexpr auto kNaN = std::numeric_limits<double>::quiet_NaN();

constexpr auto kCanInterfaceDefault = "can0";

// at 100hz, this is 1 request per second
constexpr auto kInformationCounter = 100u;

constexpr auto kResponseTimeout = std::chrono::seconds(2);

AllegroHandDriver::AllegroHandDriver(
  std::shared_ptr<rclcpp::Logger> shared_logger,
  std::shared_ptr<rclcpp::Clock> shared_clock,
  bool auto_servo_on)
: logger_(shared_logger),
  clock_(shared_clock),
  io_(nullptr),
  protocol_(nullptr),
  can_interface_name_(kCanInterfaceDefault),
  heartbeat_(),
  device_id_(0),
  periodic_data_set_(false),
  hardware_version_(""),
  firmware_version_(""),
  hand_side_(""),
  temperature_(0),
  servo_status_(false),
  is_fault_(std::nullopt),
  serial_number_(""),
  hand_position_status_(),
  hand_temperature_status_(),
  hand_torque_commands_(),
  hand_position_commands_(),
  servo_command_(auto_servo_on),
  is_ready_(false),
  information_counter_(0u),
  waiting_for_response_(false),
  is_responsive_()
{
  init_joint_data();
}

AllegroHandDriver::~AllegroHandDriver()
{
}

std::string AllegroHandDriver::hardware_version() const
{
  return hardware_version_;
}

std::string AllegroHandDriver::firmware_version() const
{
  return firmware_version_;
}

std::string AllegroHandDriver::hand_side() const
{
  return hand_side_;
}

uint8_t AllegroHandDriver::temperature() const
{
  return temperature_;
}

bool AllegroHandDriver::configure()
{
  /// @note this allows for mock injection when testing
  if (!io_) {
    io_ = std::make_shared<CanSocket>(logger_, clock_);
  }

  /// @note this allows for mock injection when testing
  if (!protocol_) {
    protocol_ = std::make_shared<AllegroHandProtocol>();
  }

  if (!io_->can_open(can_interface_name_)) {
    RCLCPP_ERROR(*logger_, "Failed to open CAN interface: %s.", can_interface_name_.c_str());
    return false;
  }

  init_joint_data();

  // reset so we re-request periodic reads again
  periodic_data_set_ = false;

  RCLCPP_INFO(*logger_, "Configuration successful.");
  return true;
}

void AllegroHandDriver::cleanup()
{
  io_->can_close();

  protocol_.reset();
  io_.reset();
}

void AllegroHandDriver::update()
{
  /// @bug Current implementation produces a false unresponsive state after the
  /// first information is requested but before any frame could be processed.
  check_response();

  process_frames();

  update_ready();

  update_information();
  update_serial_number();

  if (!periodic_data_set_) {
    request_periodic_read();
  }

  process_commands();
}

std::string AllegroHandDriver::can_interface_name() const
{
  return can_interface_name_;
}

void AllegroHandDriver::set_can_interface_name(const std::string & name)
{
  can_interface_name_ = name;
}

time_point AllegroHandDriver::heartbeat() const
{
  return heartbeat_.value_or(time_point());
}

bool AllegroHandDriver::set_servo_on()
{
  // only allow servo ON if the hand is ready or if the hand is in fault
  if (is_ready_ || (is_fault_.has_value() && is_fault_.value())) {
    servo_command_ = true;
    return true;
  }
  return false;
}

bool AllegroHandDriver::set_servo_off()
{
  servo_command_ = false;
  return true;
}

bool AllegroHandDriver::servo_status() const
{
  return servo_status_;
}

bool AllegroHandDriver::is_ready() const
{
  return is_ready_;
}

bool AllegroHandDriver::is_fault() const
{
  return is_fault_.value_or(false);
}

void AllegroHandDriver::process_frames()
{
  can_frame frame;
  while (io_->read_frame(frame)) {
    process_frame(frame);
  }
}

const AllegroHandDriver::HandStatus & AllegroHandDriver::hand_position_states() const
{
  return hand_position_status_;
}

const AllegroHandDriverInterface::HandStatus & AllegroHandDriver::hand_temperature_states() const
{
  return hand_temperature_status_;
}

AllegroHandDriver::HandCommands & AllegroHandDriver::hand_torque_commands()
{
  return hand_torque_commands_;
}

AllegroHandDriver::HandCommands & AllegroHandDriver::hand_position_commands()
{
  return hand_position_commands_;
}

void AllegroHandDriver::init_joint_data()
{
  // invalidate all finger joints position status
  std::for_each(
    hand_position_status_.begin(), hand_position_status_.end(), [](auto & finger) {
      std::for_each(
        finger.begin(), finger.end(), [](auto & joint) {
          joint = kNaN;
        });
    });

  // invalidate all finger joints temperature status
  std::for_each(
    hand_temperature_status_.begin(), hand_temperature_status_.end(), [](auto & finger) {
      std::for_each(
        finger.begin(), finger.end(), [](auto & joint) {
          joint = kNaN;
        });
    });

  // invalidate all finger torque joints torque commands
  std::for_each(
    hand_torque_commands_.begin(), hand_torque_commands_.end(), [](auto & finger) {
      std::for_each(
        finger.begin(), finger.end(), [](auto & joint) {
          joint = 0.0;
        });
    });

  // invalidate all finger position joints position commands
  /// @todo initialize to current position instead?
  std::for_each(
    hand_position_commands_.begin(), hand_position_commands_.end(), [](auto & finger) {
      std::for_each(
        finger.begin(), finger.end(), [](auto & joint) {
          joint = kNaN;
        });
    });
}

bool AllegroHandDriver::process_frame(const can_frame & frame)
{
  const auto msg_id = frame.can_id & kMessageIdMask;
  switch (msg_id) {
    case kInformation:
      return process_information(frame);

    case kSerial:
      return process_serial_number(frame);

    case kPositionFinger1:
      return process_finger_position(frame, kFinger1);

    case kPositionFinger2:
      return process_finger_position(frame, kFinger2);

    case kPositionFinger3:
      return process_finger_position(frame, kFinger3);

    case kPositionFinger4:
      return process_finger_position(frame, kFinger4);

    case kTemperatureFinger1:
      return process_finger_temperature(frame, kFinger1);

    case kTemperatureFinger2:
      return process_finger_temperature(frame, kFinger2);

    case kTemperatureFinger3:
      return process_finger_temperature(frame, kFinger3);

    case kTemperatureFinger4:
      return process_finger_temperature(frame, kFinger4);

    case kStatus:
      return process_status(frame);

    default:
      RCLCPP_WARN(*logger_, "Received unknown frame %s", io_->to_string(frame).c_str());
      return false;
  }
}

bool AllegroHandDriver::process_information(const can_frame & frame)
{
  auto to_version = [](uint16_t version) {
      return std::to_string(version >> 8) + "." + std::to_string(version & 0xFF);
    };

  auto to_side = [](uint8_t side) {
      return (side == 0) ? "right" : "left";
    };

  uint16_t hardware_version, firmware_version;
  uint8_t hand_side, status;
  if (!protocol_->parse_information(
      frame, hardware_version, firmware_version, hand_side,
      temperature_, status))
  {
    return false;
  }

  // using the information frame as a heartbeat
  heartbeat_ = clock::now();
  waiting_for_response_ = false;

  hardware_version_ = to_version(hardware_version);
  firmware_version_ = to_version(firmware_version);
  hand_side_ = to_side(hand_side);

  /// @bug servo status does not change, not even after a servo ON
  servo_status_ = status & kStatusServo;
  is_fault_ = status & kFaultMask;

  RCLCPP_INFO_ONCE(
    *logger_, "Device information: hardware version %s, firmware version %s, "
    "%s hand, palm temperature %u ºC, servo is %s.", hardware_version_.c_str(),
    firmware_version_.c_str(), hand_side_.c_str(), temperature_,
    servo_status_ ? "ON" : "OFF");

  if (hardware_version_ < "4.0") {
    throw std::runtime_error("Unsupported hardware version.");
  }

  if (is_fault_.value()) {
    if (status & kJointsTemperatureFault) {
      RCLCPP_ERROR(*logger_, "Joints temperature fault detected.");
    }

    if (status & kJointsTemperatureThrottle) {
      RCLCPP_ERROR_THROTTLE(*logger_, *clock_, 10000, "Joints temperature throttle detected.");
    }

    if (status & kJointsCommunicationTimeout) {
      RCLCPP_ERROR(*logger_, "Joints communication timeout detected.");
    }

    if (status & kPalmTemperatureFault) {
      RCLCPP_ERROR(*logger_, "Palm temperature fault detected.");
    }
  }

  return true;
}

bool AllegroHandDriver::process_serial_number(const can_frame & frame)
{
  if (!protocol_->parse_serial_number(frame, serial_number_)) {
    RCLCPP_DEBUG(
      *logger_, "Failed to parse serial number frame %s.",
      io_->to_string(frame).c_str());
    return false;
  }

  RCLCPP_INFO_ONCE(*logger_, "Serial number: %s.", serial_number_.c_str());
  return true;
}

bool AllegroHandDriver::process_finger_position(const can_frame & frame, unsigned int finger_index)
{
  if (!protocol_->parse_finger_position(
      frame,
      hand_position_status_[finger_index][kJoint1],
      hand_position_status_[finger_index][kJoint2],
      hand_position_status_[finger_index][kJoint3],
      hand_position_status_[finger_index][kJoint4]))
  {
    RCLCPP_DEBUG(
      *logger_, "Failed to parse finger position frame %s.",
      io_->to_string(frame).c_str());
    return false;
  }

  // assume the received frame was the result of a periodic read
  periodic_data_set_ = true;

  return true;
}

bool AllegroHandDriver::process_finger_temperature(
  const can_frame & frame, unsigned int finger_index)
{
  if (!protocol_->parse_finger_temperature(
      frame,
      hand_temperature_status_[finger_index][kJoint1],
      hand_temperature_status_[finger_index][kJoint2],
      hand_temperature_status_[finger_index][kJoint3],
      hand_temperature_status_[finger_index][kJoint4]))
  {
    RCLCPP_DEBUG(
      *logger_, "Failed to parse finger temperature frame %s.",
      io_->to_string(frame).c_str());
    return false;
  }

  // assume the received frame was the result of a periodic read
  periodic_data_set_ = true;

  return true;
}

bool AllegroHandDriver::process_status(const can_frame & frame)
{
  uint8_t status;
  if (!protocol_->parse_status(frame, status)) {
    RCLCPP_DEBUG(
      *logger_, "Failed to parse status frame %s.",
      io_->to_string(frame).c_str());
    return false;
  }

  servo_status_ = status & kStatusServo;
  is_fault_ = status & kFaultMask;
  return true;
}

void AllegroHandDriver::update_information()
{
  if (information_counter_ == 0u) {
    request_information();
    information_counter_ = kInformationCounter;
  } else {
    --information_counter_;
  }
}

void AllegroHandDriver::update_serial_number()
{
  if (serial_number_.empty()) {
    request_serial_number();
  }
}

void AllegroHandDriver::update_ready()
{
  /// @note in order to be ready, the hand must meet the following conditions:
  /// - fault status received and no faults reported
  /// - all joints must have a valid value

  // no need to check all finger joints, one joint per finger is enough
  is_ready_ =
    is_fault_.has_value() && !is_fault_.value() &&
    !std::isnan(hand_position_status_[kFinger1][kJoint1]) &&
    !std::isnan(hand_position_status_[kFinger2][kJoint1]) &&
    !std::isnan(hand_position_status_[kFinger3][kJoint1]) &&
    !std::isnan(hand_position_status_[kFinger4][kJoint1]);
}

void AllegroHandDriver::request_servo_on()
{
  can_frame frame;
  protocol_->create_servo_on_request(frame, device_id_);
  io_->write_frame(frame);
}

void AllegroHandDriver::request_servo_off()
{
  can_frame frame;
  protocol_->create_servo_off_request(frame, device_id_);
  io_->write_frame(frame);
}

void AllegroHandDriver::request_information()
{
  can_frame frame;
  protocol_->create_information_request(frame, device_id_);
  io_->write_frame(frame);

  // using the information request as a heartbeat
  waiting_for_response_ = true;
}

void AllegroHandDriver::request_serial_number()
{
  can_frame frame;
  protocol_->create_serial_number_request(frame, device_id_);
  io_->write_frame(frame);
}

void AllegroHandDriver::request_periodic_read()
{
  can_frame frame;
  /// @todo make these configurable
  protocol_->create_periodic_read_request(frame, device_id_, 10, 0, 1000, 0);
  io_->write_frame(frame);
}

void AllegroHandDriver::request_status()
{
  can_frame frame;
  protocol_->create_status_request(frame, device_id_);
  io_->write_frame(frame);
}

void AllegroHandDriver::process_commands()
{
  process_servo_command();
  process_torque_commands();
  process_position_commands();
}

void AllegroHandDriver::process_servo_command()
{
  // wait for device to be responsive before sending the next servo command
  if (!is_responsive_.has_value() || !is_responsive_.value()) {
    return;
  }

  /// @note wait for the servo command to be set before sending the request to
  /// the hand. Notify faults are being cleared when the servo command is set to
  /// ON and a fault is detected.
  if (servo_command_.has_value()) {
    bool request_sent = false;
    if (servo_command_.value() && is_ready()) {
      request_servo_on();
      request_sent = true;
      RCLCPP_INFO(*logger_, "Servo ON.");

    } else if (servo_command_.value() && !is_ready()) {
      // take action only if we are in fault
      if (is_fault_.has_value() && is_fault_.value()) {
        request_servo_on();
        request_sent = true;
        RCLCPP_INFO(*logger_, "Clearing faults and servo ON.");
      }
    } else if (!servo_command_.value()) {
      request_servo_off();
      request_sent = true;
      RCLCPP_INFO(*logger_, "Servo OFF.");
    }

    if (request_sent) {
      servo_command_.reset();

      // reset the counter so we give some time to the hand to process the
      // command before querying the status
      information_counter_ = kInformationCounter;
    }
  }
}

void AllegroHandDriver::process_torque_commands()
{
  can_frame frame;
  for (auto finger_index = 0u; finger_index < kNumFingers; ++finger_index) {
    const auto & finger = hand_torque_commands_[finger_index];

    // check all joint commands values are valid
    if (std::all_of(
        finger.begin(), finger.end(), [](const auto & joint) {
          return std::isfinite(joint);
        }))
    {
      protocol_->create_set_torque_finger_request(
        frame, device_id_, finger_index,
        finger[kJoint1], finger[kJoint2], finger[kJoint3], finger[kJoint4]);
      io_->write_frame(frame);
    }
  }
}

void AllegroHandDriver::process_position_commands()
{
  can_frame frame;
  for (auto finger_index = 0u; finger_index < kNumFingers; ++finger_index) {
    const auto & finger = hand_position_commands_[finger_index];

    // check all joint commands values are valid
    if (std::all_of(
        finger.begin(), finger.end(), [](const auto & joint) {
          return std::isfinite(joint);
        }))
    {
      protocol_->create_set_position_finger_request(
        frame, device_id_, finger_index,
        finger[kJoint1], finger[kJoint2], finger[kJoint3], finger[kJoint4]);
      io_->write_frame(frame);
    }
  }
}

void AllegroHandDriver::check_response()
{
  // skip the response check while we are not actively waiting for a response
  if (!waiting_for_response_) {
    return;
  }

  // at this point we are waiting for a response but no heartbeat has been received at all
  if (!heartbeat_.has_value()) {
    RCLCPP_ERROR_ONCE(*logger_, "Device is unresponsive. No heartbeat received.");
    is_responsive_ = false;

    // probably redundant, but just in case
    periodic_data_set_ = false;
    return;
  }

  // check if the device is not responding
  const auto since_heartbeat = clock::now() - heartbeat_.value();
  if (since_heartbeat > kResponseTimeout) {
    RCLCPP_ERROR_THROTTLE(
      *logger_, *clock_, 5000,
      "Device is unresponsive. Last heartbeat received %f seconds ago.",
      std::chrono::duration<double>(since_heartbeat).count());
    is_responsive_ = false;

    // make sure we request periodic reads again
    periodic_data_set_ = false;
    return;
  } else {
    // at this point check if device was unresponsive, then recover by sending a new servo on
    if (is_responsive_.has_value() && !is_responsive_.value()) {
      RCLCPP_INFO(*logger_, "Device is responsive again. Resending servo command.");
      servo_command_ = true;
    }

    is_responsive_ = true;
  }
}

}  // namespace allegro_hand_driver
