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

#include "rclcpp/utilities.hpp"

class AllegroHandDriverMock : public allegro_hand_driver::AllegroHandDriverInterface
{
public:
  MOCK_METHOD(bool, configure, (), (override));
  MOCK_METHOD(void, cleanup, (), (override));

  MOCK_METHOD(void, update, (), (override));

  MOCK_METHOD(std::string, can_interface_name, (), (const, override));
  MOCK_METHOD(void, set_can_interface_name, (const std::string & name), (override));

  MOCK_METHOD(bool, set_servo_on, (), (override));
  MOCK_METHOD(bool, set_servo_off, (), (override));

  MOCK_METHOD(bool, servo_status, (), (const, override));

  MOCK_METHOD(bool, is_ready, (), (const, override));

  MOCK_METHOD(const HandStatus &, hand_position_states, (), (const, override));

  MOCK_METHOD(HandCommands &, hand_torque_commands, (), (override));
  MOCK_METHOD(HandCommands &, hand_position_commands, (), (override));
};

using ::testing::AtLeast;
using ::testing::Return;

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

static const std::vector<std::string> kFingerNames = {"index", "middle", "pinky", "thumb"};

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

  node_ = std::make_unique<FriendAllegroHandNode>(options_);

  node_->driver_ = driver_mock_;
}

void AllegroHandNodeTest::TearDown()
{
  node_.reset();
}

void AllegroHandNodeTest::test_on_configure()
{
  rclcpp_lifecycle::State state;

  EXPECT_CALL(*driver_mock_, set_can_interface_name("can0")).Times(2);
  EXPECT_CALL(*driver_mock_, set_can_interface_name("can1")).Times(1);
  EXPECT_CALL(*driver_mock_, configure())
  .Times(3)
  .WillOnce(Return(false))
  .WillRepeatedly(Return(true));

  ASSERT_EQ(node_->on_configure(state), CallbackReturn::FAILURE);
  ASSERT_EQ(node_->on_configure(state), CallbackReturn::SUCCESS);

  node_->set_parameter(rclcpp::Parameter("can_device", "can1"));
  ASSERT_EQ(node_->on_configure(state), CallbackReturn::SUCCESS);
}

void AllegroHandNodeTest::test_on_cleanup()
{
  rclcpp_lifecycle::State state;

  EXPECT_CALL(*driver_mock_, cleanup()).Times(1);

  ASSERT_EQ(node_->on_cleanup(state), CallbackReturn::SUCCESS);
}

void AllegroHandNodeTest::test_on_activate()
{
  rclcpp_lifecycle::State state;

  EXPECT_CALL(*driver_mock_, update()).Times(AtLeast(1));

  ASSERT_EQ(node_->on_activate(state), CallbackReturn::SUCCESS);

  ASSERT_TRUE(node_->runner_thread_.joinable());

  // give some time for thread to make the calls to the driver
  std::this_thread::sleep_for(std::chrono::seconds(1));
}

void AllegroHandNodeTest::test_on_deactivate()
{
  rclcpp_lifecycle::State state;

  ASSERT_EQ(node_->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_FALSE(node_->runner_thread_.joinable());

  ASSERT_EQ(node_->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_TRUE(node_->runner_thread_.joinable());

  // thread was stopped
  ASSERT_EQ(node_->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_FALSE(node_->runner_thread_.joinable());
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
