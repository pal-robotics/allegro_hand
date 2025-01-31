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

#include "test_allegro_hand_node.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "allegro_hand_driver/allegro_hand_driver.hpp"

#include "allegro_hand_node/allegro_hand_node.hpp"

#include "gmock/gmock.h"

#include "gtest/gtest.h"

#include "lifecycle_msgs/msg/transition.hpp"

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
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

using ::testing::AtLeast;
using ::testing::Return;
using ::testing::ReturnRef;
using ::testing::_;

using Transition = lifecycle_msgs::msg::Transition;

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using rclcpp_lifecycle::State;

static const std::vector<std::string> kFingerNames = {"index", "middle", "pinky", "thumb"};

namespace
{
auto spin_for = [](auto & executor, auto duration)
  {
    auto timeout = std::chrono::system_clock::now() + duration;
    while (std::chrono::system_clock::now() < timeout) {
      executor.spin_once(std::chrono::milliseconds(10));
    }
  };
}  // namespace

void AllegroHandNodeTest::SetUpTestCase()
{
  rclcpp::init(0, nullptr);
}

void AllegroHandNodeTest::TearDownTestCase()
{
  rclcpp::shutdown();
}

void AllegroHandNodeTest::SetUp()
{
  driver_mock_ = std::make_shared<AllegroHandDriverMock>();
  diagnostics_mock_ = std::make_shared<AllegroHandDiagnosticsMock>();

  node_ = std::make_unique<FriendAllegroHandNode>(options_);

  node_->driver_ = driver_mock_;
  node_->diagnostics_ = diagnostics_mock_;
}

void AllegroHandNodeTest::TearDown()
{
  node_.reset();
}

void AllegroHandNodeTest::test_on_configure()
{
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(2);
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can1")).Times(1);
  EXPECT_CALL(*driver_mock_, configure())
  .Times(3)
  .WillOnce(Return(false))
  .WillRepeatedly(Return(true));

  EXPECT_CALL(*diagnostics_mock_, set_hardware_id("right hand")).Times(1);
  EXPECT_CALL(*diagnostics_mock_, set_hardware_id("left hand")).Times(1);

  ASSERT_EQ(node_->on_configure(State()), CallbackReturn::FAILURE);
  ASSERT_EQ(node_->on_configure(State()), CallbackReturn::SUCCESS);

  node_->set_parameter(rclcpp::Parameter("can_device", "can1"));
  node_->set_parameter(rclcpp::Parameter("side", "left"));
  ASSERT_EQ(node_->on_configure(State()), CallbackReturn::SUCCESS);
}

void AllegroHandNodeTest::test_on_cleanup()
{
  EXPECT_CALL(*driver_mock_, cleanup()).Times(1);

  ASSERT_EQ(node_->on_cleanup(State()), CallbackReturn::SUCCESS);

  ASSERT_EQ(node_->driver_, nullptr);
  ASSERT_EQ(node_->diagnostics_, nullptr);
}

void AllegroHandNodeTest::test_on_activate()
{
  const auto kHeartbeat = allegro_hand_driver::clock::now();

  allegro_hand_driver::AllegroHandDriver::HandStatus hand_status;

  EXPECT_CALL(*driver_mock_, update()).Times(AtLeast(1));

  EXPECT_CALL(*driver_mock_, heartbeat()).Times(AtLeast(1)).WillRepeatedly(Return(kHeartbeat));
  EXPECT_CALL(*driver_mock_, hardware_version()).Times(AtLeast(1)).WillRepeatedly(Return("1.2"));
  EXPECT_CALL(*driver_mock_, firmware_version()).Times(AtLeast(1)).WillRepeatedly(Return("3.4"));
  EXPECT_CALL(*driver_mock_, hand_side()).Times(AtLeast(1)).WillRepeatedly(Return("left"));
  EXPECT_CALL(*driver_mock_, temperature()).Times(AtLeast(1)).WillRepeatedly(Return(42));
  EXPECT_CALL(*driver_mock_, hand_temperature_states())
  .Times(AtLeast(1)).WillRepeatedly(ReturnRef(hand_status));

  EXPECT_CALL(*diagnostics_mock_, start()).Times(1);

  EXPECT_CALL(*diagnostics_mock_, update_diagnostics(_)).Times(AtLeast(1));

  ASSERT_EQ(node_->on_activate(State()), CallbackReturn::SUCCESS);

  ASSERT_TRUE(node_->runner_thread_.joinable());

  // give some time for thread to make the calls to the driver
  std::this_thread::sleep_for(std::chrono::seconds(1));
}

void AllegroHandNodeTest::test_on_deactivate()
{
  const auto kHeartbeat = allegro_hand_driver::clock::now();

  EXPECT_CALL(*driver_mock_, update()).Times(AtLeast(0));

  EXPECT_CALL(*driver_mock_, heartbeat()).WillRepeatedly(Return(kHeartbeat));
  EXPECT_CALL(*driver_mock_, hardware_version()).WillRepeatedly(Return("1.2"));
  EXPECT_CALL(*driver_mock_, firmware_version()).WillRepeatedly(Return("3.4"));
  EXPECT_CALL(*driver_mock_, hand_side()).WillRepeatedly(Return("left"));
  EXPECT_CALL(*driver_mock_, temperature()).WillRepeatedly(Return(42));

  EXPECT_CALL(*diagnostics_mock_, start()).Times(1);
  EXPECT_CALL(*diagnostics_mock_, stop()).Times(2);

  // may be called depending on the timing of activation and deactivation
  EXPECT_CALL(*diagnostics_mock_, update_diagnostics(_)).Times(AtLeast(0));

  ASSERT_EQ(node_->on_deactivate(State()), CallbackReturn::SUCCESS);
  ASSERT_FALSE(node_->runner_thread_.joinable());

  ASSERT_EQ(node_->on_activate(State()), CallbackReturn::SUCCESS);
  ASSERT_TRUE(node_->runner_thread_.joinable());

  // thread was stopped
  ASSERT_EQ(node_->on_deactivate(State()), CallbackReturn::SUCCESS);
  ASSERT_FALSE(node_->runner_thread_.joinable());
}

void AllegroHandNodeTest::test_joint_states()
{
  const auto kHeartbeat = allegro_hand_driver::clock::now();

  allegro_hand_driver::AllegroHandDriver::HandStatus hand_status;

  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(1);
  EXPECT_CALL(*driver_mock_, configure()).Times(1).WillOnce(Return(true));
  EXPECT_CALL(*driver_mock_, update()).Times(AtLeast(1));

  EXPECT_CALL(*driver_mock_, heartbeat()).Times(AtLeast(1)).WillRepeatedly(Return(kHeartbeat));
  EXPECT_CALL(*driver_mock_, hardware_version()).Times(AtLeast(1)).WillRepeatedly(Return("1.2"));
  EXPECT_CALL(*driver_mock_, firmware_version()).Times(AtLeast(1)).WillRepeatedly(Return("3.4"));
  EXPECT_CALL(*driver_mock_, hand_side()).Times(AtLeast(1)).WillRepeatedly(Return("left"));
  EXPECT_CALL(*driver_mock_, temperature()).Times(AtLeast(1)).WillRepeatedly(Return(42));
  EXPECT_CALL(*driver_mock_, hand_temperature_states())
  .Times(AtLeast(1)).WillRepeatedly(ReturnRef(hand_status));

  EXPECT_CALL(*diagnostics_mock_, set_hardware_id(_)).Times(1);

  EXPECT_CALL(*diagnostics_mock_, start()).Times(1);

  EXPECT_CALL(*diagnostics_mock_, update_diagnostics(_)).Times(AtLeast(1));

  // fill the finger position states
  for (auto finger_idx = 0u; finger_idx < allegro_hand_driver::kNumFingers; ++finger_idx) {
    for (auto joint_idx = 0u; joint_idx < allegro_hand_driver::kNumJoints; ++joint_idx) {
      auto position_value = 1.0 + finger_idx * allegro_hand_driver::kNumJoints + joint_idx;
      hand_status[finger_idx][joint_idx] = position_value;
    }
  }

  EXPECT_CALL(*driver_mock_, hand_position_states())
  .Times(AtLeast(1)).WillRepeatedly(ReturnRef(hand_status));

  // subscribe to joint_states
  sensor_msgs::msg::JointState::SharedPtr joint_states;
  const auto topic_name = "/" + std::string(node_->get_name()) + "/joint_states";
  auto joint_states_subs = node_->create_subscription<sensor_msgs::msg::JointState>(
    topic_name, 1, [&](sensor_msgs::msg::JointState::SharedPtr msg) {
      joint_states = msg;
    });

  ASSERT_EQ(node_->trigger_transition(Transition::TRANSITION_CONFIGURE).label(), "inactive");
  ASSERT_EQ(node_->trigger_transition(Transition::TRANSITION_ACTIVATE).label(), "active");

  // process callbacks
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());

  spin_for(executor, std::chrono::seconds(1));

  ASSERT_TRUE(joint_states);

  ASSERT_EQ(joint_states->name.size(), allegro_hand_driver::kTotalDegreesOfFreedom);
  ASSERT_EQ(joint_states->position.size(), allegro_hand_driver::kTotalDegreesOfFreedom);
  ASSERT_TRUE(joint_states->velocity.empty());
  ASSERT_TRUE(joint_states->effort.empty());

  // check position values
  for (auto i = 0u; i < joint_states->position.size(); ++i) {
    const auto position_value = 1.0 + i;
    ASSERT_EQ(joint_states->position[i], position_value);
  }
}

void AllegroHandNodeTest::test_joint_commands()
{
  const auto kHeartbeat = allegro_hand_driver::clock::now();

  allegro_hand_driver::AllegroHandDriver::HandStatus hand_status;
  allegro_hand_driver::AllegroHandDriver::HandCommands hand_commands;

  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(1);
  EXPECT_CALL(*driver_mock_, configure()).Times(1).WillOnce(Return(true));
  EXPECT_CALL(*driver_mock_, update()).Times(AtLeast(1));

  EXPECT_CALL(*driver_mock_, heartbeat()).Times(AtLeast(1)).WillRepeatedly(Return(kHeartbeat));
  EXPECT_CALL(*driver_mock_, hardware_version()).Times(AtLeast(1)).WillRepeatedly(Return("1.2"));
  EXPECT_CALL(*driver_mock_, firmware_version()).Times(AtLeast(1)).WillRepeatedly(Return("3.4"));
  EXPECT_CALL(*driver_mock_, hand_side()).Times(AtLeast(1)).WillRepeatedly(Return("left"));
  EXPECT_CALL(*driver_mock_, temperature()).Times(AtLeast(1)).WillRepeatedly(Return(42));
  EXPECT_CALL(*driver_mock_, hand_temperature_states())
  .Times(AtLeast(1)).WillRepeatedly(ReturnRef(hand_status));

  EXPECT_CALL(*diagnostics_mock_, set_hardware_id(_)).Times(1);

  EXPECT_CALL(*diagnostics_mock_, start()).Times(1);

  EXPECT_CALL(*diagnostics_mock_, update_diagnostics(_)).Times(AtLeast(1));

  EXPECT_CALL(*driver_mock_, hand_position_states())
  .Times(AtLeast(1)).WillRepeatedly(ReturnRef(hand_status));

  EXPECT_CALL(*driver_mock_, hand_torque_commands())
  .Times(1).WillOnce(ReturnRef(hand_commands));

  // publish joint_commands
  /// @note using a sepate node for the publisher, the lifecycle one
  /// does weird stuff about publisher activation
  auto node = std::make_shared<rclcpp::Node>("test_allegro_hand_node");
  const auto topic_name = "/" + std::string(node_->get_name()) + "/joint_commands";
  auto joint_commands_pub = node->create_publisher<allegro_hand_node::CommandsMsg>(topic_name, 1);

  ASSERT_EQ(node_->trigger_transition(Transition::TRANSITION_CONFIGURE).label(), "inactive");
  ASSERT_EQ(node_->trigger_transition(Transition::TRANSITION_ACTIVATE).label(), "active");

  // prepare joint_commands message
  sensor_msgs::msg::JointState joint_commands_msg;
  joint_commands_msg.name.resize(allegro_hand_driver::kTotalDegreesOfFreedom);
  joint_commands_msg.effort.resize(allegro_hand_driver::kTotalDegreesOfFreedom);

  for (auto i = 0u; i < allegro_hand_driver::kTotalDegreesOfFreedom; ++i) {
    joint_commands_msg.name[i] = kFingerNames[i / allegro_hand_driver::kNumJoints] +
      "_joint_" + std::to_string(i % allegro_hand_driver::kNumJoints + 1);

    joint_commands_msg.effort[i] = 1.0 + i;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_->get_node_base_interface());
  executor.add_node(node);

  // publish joint_commands message
  joint_commands_pub->publish(joint_commands_msg);

  spin_for(executor, std::chrono::seconds(1));

  // check command values
  for (auto i = 0u; i < hand_commands.size(); ++i) {
    for (auto j = 0u; j < hand_commands[i].size(); ++j) {
      ASSERT_EQ(hand_commands[i][j], 1.0 + i * allegro_hand_driver::kNumJoints + j);
    }
  }
}

TEST_F(AllegroHandNodeTest, test_on_configure)
{
  test_on_configure();
}

TEST_F(AllegroHandNodeTest, test_on_cleanup)
{
  test_on_cleanup();
}

TEST_F(AllegroHandNodeTest, test_on_activate)
{
  test_on_activate();
}

TEST_F(AllegroHandNodeTest, test_on_deactivate)
{
  test_on_deactivate();
}

TEST_F(AllegroHandNodeTest, test_joint_states)
{
  test_joint_states();
}

TEST_F(AllegroHandNodeTest, test_joint_commands)
{
  test_joint_commands();
}
