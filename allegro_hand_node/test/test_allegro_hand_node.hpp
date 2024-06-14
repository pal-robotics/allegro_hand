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

#ifndef TEST_ALLEGRO_HAND_NODE_HPP_
#define TEST_ALLEGRO_HAND_NODE_HPP_

#include <memory>

#include "allegro_hand_node/allegro_hand_node.hpp"

#include "gtest/gtest.h"

#include "rclcpp/node_options.hpp"

// forward declarations
class AllegroHandDriverMock;
class AllegroHandDiagnosticsMock;

class FriendAllegroHandNode : public allegro_hand_node::AllegroHandNode
{
  friend class AllegroHandNodeTest;

public:
  explicit FriendAllegroHandNode(const rclcpp::NodeOptions & options)
  : allegro_hand_node::AllegroHandNode(options) {}
};

class AllegroHandNodeTest : public ::testing::Test
{
public:
  static void SetUpTestCase();
  static void TearDownTestCase();

  void SetUp();
  void TearDown();

  void test_on_configure();
  void test_on_cleanup();
  void test_on_activate();
  void test_on_deactivate();

  void test_joint_states();
  void test_joint_commands();

protected:
  rclcpp::NodeOptions options_;
  std::unique_ptr<FriendAllegroHandNode> node_;
  std::shared_ptr<AllegroHandDriverMock> driver_mock_;
  std::shared_ptr<AllegroHandDiagnosticsMock> diagnostics_mock_;
};

#endif  // TEST_ALLEGRO_HAND_NODE_HPP_
