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

#include "test_allegro_hand_system.hpp"

#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "allegro_hand_system/allegro_hand_system.hpp"

#include "gmock/gmock.h"

#include "gtest/gtest.h"

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"

class AllegroHandDriverMock : public allegro_hand_driver::AllegroHandDriverInterface
{
public:
  MOCK_METHOD(bool, configure, (), (override));
  MOCK_METHOD(void, cleanup, (), (override));

  MOCK_METHOD(std::string, hardware_version, (), (const, override));
  MOCK_METHOD(std::string, firmware_version, (), (const, override));
  MOCK_METHOD(std::string, hand_side, (), (const, override));
  MOCK_METHOD(uint8_t, temperature, (), (const, override));

  MOCK_METHOD(void, update, (), (override));

  MOCK_METHOD(std::string, can_interface_name, (), (const, override));
  MOCK_METHOD(void, set_can_interface_name, (const std::string & name), (override));

  MOCK_METHOD(allegro_hand_driver::clock::time_point, heartbeat, (), (const, override));

  MOCK_METHOD(bool, set_servo_on, (), (override));
  MOCK_METHOD(bool, set_servo_off, (), (override));

  MOCK_METHOD(bool, servo_status, (), (const, override));

  MOCK_METHOD(bool, is_ready, (), (const, override));

  MOCK_METHOD(bool, is_fault, (), (const, override));

  MOCK_METHOD(const HandStatus &, hand_position_states, (), (const, override));
  MOCK_METHOD(const HandStatus &, hand_temperature_states, (), (const, override));

  MOCK_METHOD(HandCommands &, hand_torque_commands, (), (override));
  MOCK_METHOD(HandCommands &, hand_position_commands, (), (override));
};

class AllegroHandDiagnosticsMock : public allegro_hand_diagnostics::AllegroHandDiagnosticsInterface
{
public:
  MOCK_METHOD(std::string, hardware_id, (), (const, override));
  MOCK_METHOD(void, set_hardware_id, (const std::string & hardware_id), (override));

  MOCK_METHOD(bool, start, (), (override));
  MOCK_METHOD(void, stop, (), (override));

  MOCK_METHOD(
    bool, update_diagnostics, (const allegro_hand_diagnostics::Diagnostics & diagnostics),
    (override));
};

using ::testing::Return;
using ::testing::ReturnRef;
using ::testing::_;

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using rclcpp_lifecycle::State;

constexpr auto kNaN = std::numeric_limits<double>::quiet_NaN();

static const std::vector<std::string> kJoints =
{
  "finger_1_rotatory", "finger_1_flexor_1", "finger_1_flexor_2", "finger_1_flexor_3",
  "finger_2_rotatory", "finger_2_flexor_1", "finger_2_flexor_2", "finger_2_flexor_3",
  "finger_3_rotatory", "finger_3_flexor_1", "finger_3_flexor_2", "finger_3_flexor_3",
  "thumb_rotatory", "thumb_flexor_1", "thumb_flexor_2", "thumb_flexor_3"
};

static const std::vector<std::string> kInterfaces = {"position", "velocity", "effort"};
static const auto kNumInterfaces = kInterfaces.size();

void AllegroHandSystemTest::SetUpTestCase()
{
  rclcpp::init(0, nullptr);
}

void AllegroHandSystemTest::TearDownTestCase()
{
  rclcpp::shutdown();
}

void AllegroHandSystemTest::SetUp()
{
  driver_mock_ = std::make_shared<AllegroHandDriverMock>();
  diagnostics_mock_ = std::make_shared<AllegroHandDiagnosticsMock>();

  system_ = std::make_unique<FriendAllegroHandSystem>();

  system_->driver_ = driver_mock_;
  system_->diagnostics_ = diagnostics_mock_;
}

void AllegroHandSystemTest::TearDown()
{
  system_.reset();
}

void AllegroHandSystemTest::test_on_init()
{
  hardware_interface::HardwareInfo info;

  // node name is taken from the hardware info
  ASSERT_THROW(system_->on_init(info), rclcpp::exceptions::InvalidNodeNameError);

  info.name = "allegro_hand";

  ASSERT_EQ(system_->on_init(info), CallbackReturn::SUCCESS);
  ASSERT_EQ(system_->can_device_, "can0");

  info.hardware_parameters["can_device"] = "can1";
  ASSERT_EQ(system_->on_init(info), CallbackReturn::SUCCESS);
  ASSERT_EQ(system_->can_device_, "can1");
}

void AllegroHandSystemTest::test_on_configure()
{
  hardware_interface::HardwareInfo info;

  info.name = "allegro_hand";

  system_->on_init(info);
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(2);
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can1")).Times(1);
  EXPECT_CALL(*driver_mock_, configure())
  .Times(3)
  .WillOnce(Return(false))
  .WillRepeatedly(Return(true));

  EXPECT_CALL(*diagnostics_mock_, set_hardware_id("right hand")).Times(1);
  EXPECT_CALL(*diagnostics_mock_, set_hardware_id("left hand")).Times(1);

  ASSERT_EQ(system_->on_configure(State()), CallbackReturn::FAILURE);
  system_->side_ = "right";
  ASSERT_EQ(system_->on_configure(State()), CallbackReturn::SUCCESS);

  system_->can_device_ = "can1";
  system_->side_ = "left";
  ASSERT_EQ(system_->on_configure(State()), CallbackReturn::SUCCESS);
}

void AllegroHandSystemTest::test_on_cleanup()
{
  hardware_interface::HardwareInfo info;

  info.name = "allegro_hand";

  system_->on_init(info);
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(1);
  EXPECT_CALL(*driver_mock_, configure())
  .Times(1)
  .WillOnce(Return(true));

  EXPECT_CALL(*diagnostics_mock_, set_hardware_id("top hand")).Times(1);

  system_->side_ = "top";
  ASSERT_EQ(system_->on_configure(State()), CallbackReturn::SUCCESS);

  EXPECT_CALL(*driver_mock_, cleanup()).Times(1);

  ASSERT_EQ(system_->on_cleanup(State()), CallbackReturn::SUCCESS);

  ASSERT_EQ(system_->driver_, nullptr);
  ASSERT_EQ(system_->diagnostics_, nullptr);
}

void AllegroHandSystemTest::test_on_activate()
{
  hardware_interface::HardwareInfo info;
  info.name = "allegro_hand";
  system_->on_init(info);

  EXPECT_CALL(*diagnostics_mock_, start()).Times(1u);

  ASSERT_EQ(system_->on_activate(State()), CallbackReturn::SUCCESS);
}

void AllegroHandSystemTest::test_on_deactivate()
{
  hardware_interface::HardwareInfo info;

  info.name = "allegro_hand";

  system_->on_init(info);
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(1);
  EXPECT_CALL(*driver_mock_, configure())
  .Times(1)
  .WillOnce(Return(true));

  EXPECT_CALL(*diagnostics_mock_, set_hardware_id("right hand")).Times(1);

  system_->side_ = "right";
  ASSERT_EQ(system_->on_configure(State()), CallbackReturn::SUCCESS);
  EXPECT_CALL(*diagnostics_mock_, start()).Times(1u);

  system_->on_activate(State());
  EXPECT_CALL(*diagnostics_mock_, stop()).Times(1u);

  ASSERT_EQ(system_->on_deactivate(State()), CallbackReturn::SUCCESS);
}

void AllegroHandSystemTest::test_export_state_interfaces()
{
  auto hand_status = allegro_hand_driver::AllegroHandDriverInterface::HandStatus();

  // fill the hand_status
  auto data = 1.0;
  for (auto finger_idx = 0u; finger_idx < allegro_hand_driver::kNumFingers; ++finger_idx) {
    for (auto joint_idx = 0u; joint_idx < allegro_hand_driver::kNumJoints; ++joint_idx) {
      hand_status[finger_idx][joint_idx] = data;
      data += 1.0;
    }
  }

  EXPECT_CALL(*driver_mock_, hand_position_states()).Times(1).WillOnce(ReturnRef(hand_status));

  auto states = system_->export_state_interfaces();

  ASSERT_EQ(states.size(), allegro_hand_driver::kTotalDegreesOfFreedom * kNumInterfaces);

  for (auto i = 0u; i < states.size(); ++i) {
    const auto interface_idx = i % kNumInterfaces;

    // check states names
    const auto interface_name =
      "gripper_" + kJoints[i / kNumInterfaces] + "_joint" + "/" + kInterfaces[interface_idx];

    ASSERT_EQ(states[i].get_name(), interface_name) << "i:" << i;

    // only position interfaces have values
    if (interface_idx == 0) {
      const auto interface_value = 1.0 + (i / kNumInterfaces);
      ASSERT_EQ(states[i].get_value(), interface_value) << "i:" << i;
    } else {
      ASSERT_TRUE(std::isnan(states[i].get_value()));
    }
  }
}

void AllegroHandSystemTest::test_export_command_interfaces()
{
  auto torque_commands = allegro_hand_driver::AllegroHandDriverInterface::HandCommands();

  EXPECT_CALL(*driver_mock_, hand_torque_commands()).Times(1).WillOnce(ReturnRef(torque_commands));

  std::vector<hardware_interface::CommandInterface> commands;

  // this may throw if the commands from the driver are not initialized first
  ASSERT_NO_THROW(commands = system_->export_command_interfaces());

  ASSERT_EQ(commands.size(), allegro_hand_driver::kTotalDegreesOfFreedom);

  for (auto i = 0u; i < commands.size(); ++i) {
    // check commands names too
    const auto interface_name = "gripper_" + kJoints[i] + "_joint" + "/effort";
    ASSERT_EQ(commands[i].get_name(), interface_name);

    // set commands using the hardare interfaces
    commands[i].set_value(1.0 + i);
  }

  // check the commands are set in the hand_commands
  for (auto finger_idx = 0u; finger_idx < allegro_hand_driver::kNumFingers; ++finger_idx) {
    for (auto joint_idx = 0u; joint_idx < allegro_hand_driver::kNumJoints; ++joint_idx) {
      auto command_value = 1.0 + finger_idx * allegro_hand_driver::kNumJoints + joint_idx;
      ASSERT_EQ(torque_commands[finger_idx][joint_idx], command_value);
    }
  }
}

void AllegroHandSystemTest::test_read()
{
  rclcpp::Time time;
  rclcpp::Duration duration{std::chrono::seconds(1)};

  const auto kHeartbeat = allegro_hand_driver::clock::now();

  allegro_hand_driver::AllegroHandDriver::HandStatus hand_status;
  hardware_interface::HardwareInfo info;

  info.name = "allegro_hand";

  system_->on_init(info);
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(1);
  EXPECT_CALL(*driver_mock_, configure())
  .Times(1)
  .WillOnce(Return(true));

  EXPECT_CALL(*diagnostics_mock_, set_hardware_id("top hand")).Times(1);

  system_->side_ = "top";
  ASSERT_EQ(system_->on_configure(State()), CallbackReturn::SUCCESS);
  EXPECT_CALL(*driver_mock_, update()).Times(1);

  EXPECT_CALL(*driver_mock_, heartbeat()).Times(1).WillOnce(Return(kHeartbeat));
  EXPECT_CALL(*driver_mock_, hardware_version()).Times(1).WillRepeatedly(Return("1.2"));
  EXPECT_CALL(*driver_mock_, firmware_version()).Times(1).WillRepeatedly(Return("3.4"));
  EXPECT_CALL(*driver_mock_, hand_side()).Times(1).WillRepeatedly(Return("left"));
  EXPECT_CALL(*driver_mock_, temperature()).Times(1).WillRepeatedly(Return(42));
  EXPECT_CALL(*driver_mock_, hand_temperature_states())
  .Times(1).WillRepeatedly(ReturnRef(hand_status));

  EXPECT_CALL(*diagnostics_mock_, update_diagnostics(_)).Times(1);

  ASSERT_EQ(system_->read(time, duration), hardware_interface::return_type::OK);
}

void AllegroHandSystemTest::test_write()
{
  rclcpp::Time time;
  rclcpp::Duration duration{std::chrono::seconds(1)};

  ASSERT_EQ(system_->write(time, duration), hardware_interface::return_type::OK);
}

TEST_F(AllegroHandSystemTest, test_on_init)
{
  test_on_init();
}

TEST_F(AllegroHandSystemTest, test_on_configure)
{
  test_on_configure();
}

TEST_F(AllegroHandSystemTest, test_on_cleanup)
{
  test_on_cleanup();
}

TEST_F(AllegroHandSystemTest, test_on_activate)
{
  test_on_activate();
}

TEST_F(AllegroHandSystemTest, test_on_deactivate)
{
  test_on_deactivate();
}

TEST_F(AllegroHandSystemTest, test_export_state_interfaces)
{
  test_export_state_interfaces();
}

TEST_F(AllegroHandSystemTest, test_export_command_interfaces)
{
  test_export_command_interfaces();
}

TEST_F(AllegroHandSystemTest, test_read)
{
  test_read();
}

TEST_F(AllegroHandSystemTest, test_write)
{
  test_write();
}
