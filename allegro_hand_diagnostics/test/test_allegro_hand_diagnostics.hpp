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

#ifndef TEST_ALLEGRO_HAND_DIAGNOSTICS_HPP_
#define TEST_ALLEGRO_HAND_DIAGNOSTICS_HPP_

#include <memory>

#include "allegro_hand_diagnostics/allegro_hand_diagnostics.hpp"

#include "gtest/gtest.h"

// forward declarations
class AllegroHandDriverMock;

class FriendAllegroHandDiagnostics : public allegro_hand_diagnostics::AllegroHandDiagnostics
{
  friend class AllegroHandDiagnosticsTest;

public:
  explicit FriendAllegroHandDiagnostics(rclcpp::Node::SharedPtr node)
  : allegro_hand_diagnostics::AllegroHandDiagnostics(node) {}

  FRIEND_TEST(AllegroHandDiagnosticsTest, UpdateDiagnosticsTest);
  FRIEND_TEST(AllegroHandDiagnosticsTest, ProduceHeartbeatTest);
  FRIEND_TEST(AllegroHandDiagnosticsTest, ProduceInformationTest);
  FRIEND_TEST(AllegroHandDiagnosticsTest, ProduceTemperaturesTest);
  FRIEND_TEST(AllegroHandDiagnosticsTest, DiagnosticsPublishingTest);
};

class AllegroHandDiagnosticsTest : public ::testing::Test
{
public:
  static void SetUpTestCase();
  static void TearDownTestCase();

  void SetUp();
  void TearDown();

protected:
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<FriendAllegroHandDiagnostics> diag_;
};

#endif  // TEST_ALLEGRO_HAND_DIAGNOSTICS_HPP_
