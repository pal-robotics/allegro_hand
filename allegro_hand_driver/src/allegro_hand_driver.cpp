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

AllegroHandDriver::AllegroHandDriver(std::shared_ptr<rclcpp::Logger> logger)
: logger_(logger), io_(nullptr)
{
}

AllegroHandDriver::~AllegroHandDriver()
{
}

bool AllegroHandDriver::configure()
{
  RCLCPP_INFO(*logger_, "Configuration successful.");

  io_ = std::make_unique<CanSocket>(logger_);

  return true;
}

void AllegroHandDriver::update()
{
}

}  // namespace allegro_hand_driver
