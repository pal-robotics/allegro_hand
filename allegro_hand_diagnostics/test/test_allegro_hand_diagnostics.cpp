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

#include "test_allegro_hand_diagnostics.hpp"

#include <chrono>
#include <memory>
#include <string>

#include "allegro_hand_diagnostics/allegro_hand_diagnostics.hpp"

#include "diagnostic_updater/diagnostic_status_wrapper.hpp"

#include "rclcpp/utilities.hpp"

using allegro_hand_diagnostics::Diagnostics;

void AllegroHandDiagnosticsTest::SetUpTestCase()
{
  rclcpp::init(0, nullptr);
}

void AllegroHandDiagnosticsTest::TearDownTestCase()
{
  rclcpp::shutdown();
}

void AllegroHandDiagnosticsTest::SetUp()
{
  node_ = std::make_shared<rclcpp::Node>("allegro_hand_diagnostics_test");
  diag_ = std::make_unique<FriendAllegroHandDiagnostics>(node_);
}

void AllegroHandDiagnosticsTest::TearDown()
{
  diag_.reset();
  node_.reset();
}

TEST_F(AllegroHandDiagnosticsTest, UpdateDiagnosticsTest)
{
  const auto kHeartbeat = allegro_hand_driver::clock::now();
  constexpr auto kHwVersion = "1.2.3";
  constexpr auto kFwVersion = "4.5.6";
  constexpr auto kHandSide = "left";
  constexpr auto kTemperature = 42u;

  ASSERT_EQ(diag_->diagnostics_.heartbeat_, allegro_hand_driver::clock::time_point());
  ASSERT_TRUE(diag_->diagnostics_.hardware_version_.empty());
  ASSERT_TRUE(diag_->diagnostics_.firmware_version_.empty());
  ASSERT_TRUE(diag_->diagnostics_.hand_side_.empty());
  ASSERT_EQ(diag_->diagnostics_.temperature_, 0u);

  Diagnostics diagnostics;
  diagnostics.heartbeat_ = kHeartbeat;
  diagnostics.hardware_version_ = kHwVersion;
  diagnostics.firmware_version_ = kFwVersion;
  diagnostics.hand_side_ = kHandSide;
  diagnostics.temperature_ = kTemperature;

  ASSERT_TRUE(diag_->update_diagnostics(diagnostics));
  ASSERT_EQ(diag_->diagnostics_.heartbeat_, kHeartbeat);
  ASSERT_EQ(diag_->diagnostics_.hardware_version_, kHwVersion);
  ASSERT_EQ(diag_->diagnostics_.firmware_version_, kFwVersion);
  ASSERT_EQ(diag_->diagnostics_.hand_side_, kHandSide);
  ASSERT_EQ(diag_->diagnostics_.temperature_, kTemperature);
}

TEST_F(AllegroHandDiagnosticsTest, ProduceHeartbeatTest)
{
  diagnostic_updater::DiagnosticStatusWrapper diags;

  diag_->diagnostics_.heartbeat_ = allegro_hand_driver::clock::now();
  diag_->produce_heartbeat(diags);

  ASSERT_EQ(diags.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  ASSERT_EQ(diags.values.size(), 1u);
  ASSERT_EQ(diags.values[0].key, "Last heartbeat");

  diags.clear();

  diag_->diagnostics_.heartbeat_ = allegro_hand_driver::clock::time_point();
  diag_->produce_heartbeat(diags);

  ASSERT_EQ(diags.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  ASSERT_EQ(diags.values.size(), 1u);
  ASSERT_EQ(diags.values[0].key, "Last heartbeat");
}

TEST_F(AllegroHandDiagnosticsTest, ProduceInformationTest)
{
  diag_->diagnostics_.hardware_version_ = "1.2.3";
  diag_->diagnostics_.firmware_version_ = "4.5.6";
  diag_->diagnostics_.hand_side_ = "left";
  diag_->diagnostics_.temperature_ = 42u;

  diagnostic_updater::DiagnosticStatusWrapper diags;
  diag_->produce_information(diags);

  ASSERT_EQ(diags.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  ASSERT_EQ(diags.values.size(), 4u);
  ASSERT_EQ(diags.values[0].key, "Hardware version");
  ASSERT_EQ(diags.values[0].value, "1.2.3");
  ASSERT_EQ(diags.values[1].key, "Firmware version");
  ASSERT_EQ(diags.values[1].value, "4.5.6");
  ASSERT_EQ(diags.values[2].key, "Hand side");
  ASSERT_EQ(diags.values[2].value, "left");
  ASSERT_EQ(diags.values[3].key, "Temperature");
  ASSERT_EQ(diags.values[3].value, "42 ºC");
}

TEST_F(AllegroHandDiagnosticsTest, ProduceTemperaturesTest)
{
  diag_->diagnostics_.temperature_states_[allegro_hand_driver::kFingerThumb] =
  {{1.0, 2.0, 3.0, 4.0}};
  diag_->diagnostics_.temperature_states_[allegro_hand_driver::kFingerIndex] =
  {{5.0, 6.0, 7.0, 8.0}};
  diag_->diagnostics_.temperature_states_[allegro_hand_driver::kFingerMiddle] =
  {{9.0, 10.0, 11.0, 12.0}};
  diag_->diagnostics_.temperature_states_[allegro_hand_driver::kFingerRing] =
  {{13.0, 14.0, 15.0, 16.0}};

  diagnostic_updater::DiagnosticStatusWrapper diags;
  diag_->produce_temperatures(diags);

  ASSERT_EQ(diags.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  ASSERT_EQ(diags.values.size(), 4u);
  ASSERT_EQ(diags.values[0].key, "Thumb temperatures");
  ASSERT_EQ(diags.values[0].value, "[1, 2, 3, 4]");
  ASSERT_EQ(diags.values[1].key, "Index temperatures");
  ASSERT_EQ(diags.values[1].value, "[5, 6, 7, 8]");
  ASSERT_EQ(diags.values[2].key, "Middle temperatures");
  ASSERT_EQ(diags.values[2].value, "[9, 10, 11, 12]");
  ASSERT_EQ(diags.values[3].key, "Ring temperatures");
  ASSERT_EQ(diags.values[3].value, "[13, 14, 15, 16]");
}

TEST_F(AllegroHandDiagnosticsTest, DiagnosticsPublishingTest)
{
  diag_->set_hardware_id("left hand");
  diag_->start();

  diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr received_msg;

  // create diagnostics subscriber
  auto diag_sub = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 1u,
    [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
      received_msg = msg;
    });

  auto end_time = std::chrono::system_clock::now() + std::chrono::seconds(5u);
  while (!received_msg) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100u));
    rclcpp::spin_some(node_);

    if (std::chrono::system_clock::now() > end_time) {
      FAIL() << "Timeout while waiting for diagnostics message";
    }
  }

  ASSERT_EQ(received_msg->status.size(), 1u);
  ASSERT_EQ(received_msg->status[0].hardware_id, "left hand");

  diag_->stop();

  // make sure diagnostics are not being published any more
  received_msg.reset();

  end_time = std::chrono::system_clock::now() + std::chrono::seconds(2u);
  while (std::chrono::system_clock::now() < end_time) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100u));
    rclcpp::spin_some(node_);

    if (received_msg) {
      FAIL() << "Diagnostics message received after stopping diagnostics";
    }
  }
}
