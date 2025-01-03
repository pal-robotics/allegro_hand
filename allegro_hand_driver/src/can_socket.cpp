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

#include "allegro_hand_driver/can_socket.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <iomanip>
#include <sstream>
#include <string>

#include "rclcpp/clock.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"

namespace allegro_hand_driver
{

std::string CanSocketInterface::to_string(const can_frame & frame)
{
  std::stringstream ss;
  ss << "0x" << std::hex << frame.can_id << " [" << static_cast<int>(frame.can_dlc) << "] ";
  for (int i = 0; i < frame.can_dlc; ++i) {
    ss << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(frame.data[i]) << " ";
  }
  return ss.str();
}

CanSocket::CanSocket(std::shared_ptr<rclcpp::Logger> logger, std::shared_ptr<rclcpp::Clock> clock)
: CanSocketInterface(), logger_(logger), clock_(clock), can_socket_(0)
{
}

CanSocket::~CanSocket()
{
  CanSocket::can_close();
}

bool CanSocket::can_open(const std::string & name)
{
  // create a socket
  can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (can_socket_ == -1) {
    RCLCPP_ERROR(*logger_, "Socket creation error.");
    return false;
  }

  // set the socket to non-blocking mode
  if (fcntl(can_socket_, F_SETFL, O_NONBLOCK) == -1) {
    RCLCPP_ERROR(*logger_, "Setting non-blocking mode failed.");
    close(can_socket_);
    return false;
  }

  // specify the CAN interface
  struct sockaddr_can addr;
  struct ifreq ifr;

  std::strcpy(ifr.ifr_name, name.c_str()); // NOLINT
  ioctl(can_socket_, SIOCGIFINDEX, &ifr);

  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  // bind the socket to the CAN interface
  if (bind(can_socket_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == -1) {
    RCLCPP_ERROR(*logger_, "Socket binding failed.");
    close(can_socket_);
    return false;
  }

  return true;
}

void CanSocket::can_close()
{
  if (can_socket_ > 0) {
    close(can_socket_);
  }
}

bool CanSocket::read_frame(can_frame & frame) const
{
  ssize_t bytes_read = read(can_socket_, &frame, sizeof(frame));

  if (bytes_read == -1) {
    // report all errors except EAGAIN and EWOULDBLOCK
    if (errno != EAGAIN && errno != EWOULDBLOCK) {
      RCLCPP_ERROR(*logger_, "Read error: %s", strerror(errno));
    }
    return false;
  } else if (bytes_read == 0) {
    RCLCPP_ERROR(*logger_, "Socket is closed.");
    return false;
  }

  RCLCPP_DEBUG(*logger_, "Received frame: %s", to_string(frame).c_str());

  return true;
}

bool CanSocket::write_frame(can_frame & frame)
{
  if (write(can_socket_, &frame, sizeof(frame)) == -1) {
    // report all errors except ENOBUFS
    if (errno == EAGAIN) {
      RCLCPP_ERROR_THROTTLE(*logger_, *clock_, 10000, "Write error: %s", strerror(errno));
    } else if (errno != ENOBUFS) {
      RCLCPP_ERROR(*logger_, "Write error: %s", strerror(errno));
    }
    return false;
  }

  RCLCPP_DEBUG(*logger_, "Sending frame: %s", to_string(frame).c_str());

  return true;
}

}  // namespace allegro_hand_driver
