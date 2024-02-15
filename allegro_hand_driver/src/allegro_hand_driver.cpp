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

#include <memory>

#include "can_socket.hpp"

#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"

namespace allegro_hand_driver
{

constexpr auto kCanInterfaceDefault = "can0";

AllegroHandDriver::AllegroHandDriver(std::shared_ptr<rclcpp::Logger> logger)
: logger_(logger), io_(nullptr), can_interface_name_(kCanInterfaceDefault)
{
}

AllegroHandDriver::~AllegroHandDriver()
{
}

bool AllegroHandDriver::configure()
{
  io_ = std::make_unique<CanSocket>(logger_);

  if (!io_->can_open(can_interface_name_)) {
    RCLCPP_ERROR(*logger_, "Failed to open CAN interface: %s", can_interface_name_.c_str());
    return false;
  }

  RCLCPP_INFO(*logger_, "Configuration successful.");
  return true;
}

void AllegroHandDriver::cleanup()
{
  io_->can_close();
  io_.reset(nullptr);
}

void AllegroHandDriver::update()
{
  can_frame frame;
  while (io_->read_frame(frame)) {
    // process the frame
    /// @todo implement the frame processing
  }
}

std::string AllegroHandDriver::can_interface_name() const
{
  return can_interface_name_;
}

void AllegroHandDriver::set_can_interface_name(const std::string & name)
{
  can_interface_name_ = name;
}

}  // namespace allegro_hand_driver
