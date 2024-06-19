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

#ifndef TEST_ALLEGRO_HAND_SYSTEM_HPP_
#define TEST_ALLEGRO_HAND_SYSTEM_HPP_

#include <memory>

#include "allegro_hand_system/allegro_hand_system.hpp"

#include "gtest/gtest.h"

// forward declarations
class AllegroHandDriverMock;
class AllegroHandDiagnosticsMock;

class FriendAllegroHandSystem : public allegro_hand_system::AllegroHandSystem
{
  friend class AllegroHandSystemTest;
};

class AllegroHandSystemTest : public ::testing::Test
{
public:
  static void SetUpTestCase();
  static void TearDownTestCase();

  void SetUp();
  void TearDown();

  void test_on_init();

  void test_on_configure();
  void test_on_cleanup();
  void test_on_activate();
  void test_on_deactivate();

  void test_export_state_interfaces();
  void test_export_command_interfaces();

  void test_read();
  void test_write();

protected:
  std::unique_ptr<FriendAllegroHandSystem> system_;
  std::shared_ptr<AllegroHandDriverMock> driver_mock_;
  std::shared_ptr<AllegroHandDiagnosticsMock> diagnostics_mock_;
};

#endif  // TEST_ALLEGRO_HAND_SYSTEM_HPP_
