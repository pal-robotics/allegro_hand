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

#ifndef ALLEGRO_HAND_DRIVER__CAN_SOCKET_HPP_
#define ALLEGRO_HAND_DRIVER__CAN_SOCKET_HPP_

#include <linux/can.h>

#include <memory>
#include <string>

// forward declaration
namespace rclcpp
{
class Logger;
class Clock;
}  // namespace rclcpp

namespace allegro_hand_driver
{

class CanSocketInterface
{
public:
  CanSocketInterface() = default;
  virtual ~CanSocketInterface() = default;

  virtual bool can_open(const std::string & name) = 0;
  virtual void can_close() = 0;

  virtual bool read_frame(can_frame & frame) const = 0;
  virtual bool write_frame(can_frame & frame) = 0;

  static std::string to_string(const can_frame & frame);
};

class CanSocket : public CanSocketInterface
{
public:
  CanSocket(std::shared_ptr<rclcpp::Logger> logger, std::shared_ptr<rclcpp::Clock> clock);
  ~CanSocket() override;

  bool can_open(const std::string & name) override;
  void can_close() override;

  bool read_frame(can_frame & frame) const override;
  bool write_frame(can_frame & frame) override;

private:
  std::shared_ptr<rclcpp::Logger> logger_;
  std::shared_ptr<rclcpp::Clock> clock_;

  int can_socket_;
};

}  // namespace allegro_hand_driver

#endif  // ALLEGRO_HAND_DRIVER__CAN_SOCKET_HPP_
