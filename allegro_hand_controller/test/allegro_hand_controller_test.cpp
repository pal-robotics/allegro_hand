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
#include "gtest/gtest.h"

#include "allegro_hand_controller/allegro_hand_controller.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"


using namespace allegro_hand_controller;
using namespace controller_interface;

class TestAllegroHandController : public ::testing::Test
{
public:
  static void SetUpTestCase() {rclcpp::init(0, nullptr);}

  static void TearDownTestCase()
  {
  }

  void SetUp()
  {
    // initialize controller
    controller_ =
      std::make_unique<allegro_hand_controller::AllegroHandController>();
  }

  void TearDown()
  {
    controller_.reset(nullptr);
  }

  void SetUpController()
  {
    auto node_options = rclcpp::NodeOptions();
    std::vector<rclcpp::Parameter> parameter_overrides;
    parameter_overrides.push_back(rclcpp::Parameter("joints", joints));

    parameter_overrides.push_back(rclcpp::Parameter("control_params_file", controller_params_file));
    node_options.parameter_overrides(parameter_overrides);
    const auto result = controller_->init("allegro_hand_controller", "", node_options);
    ASSERT_EQ(result, controller_interface::return_type::OK);
    controller_->get_node()->set_parameter(rclcpp::Parameter("update_rate", 2000));
  }

protected:
  std::unique_ptr<allegro_hand_controller::AllegroHandController> controller_;

  // dummy joint state values used for tests
  std::vector<std::string> joints;
  std::string controller_params_file;

  std::vector<double> joint_states_ =
  {1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1,
    2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1,
    3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1, 1.1, 2.1, 3.1};
  std::vector<double> joint_commands_ =
  {3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1, 3.1};
};

TEST_F(TestAllegroHandController, JointNameNotSet)
{
  this->SetUpController();

  // configure failed, 'joint_name' parameter not set
  ASSERT_EQ(
    this->controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(TestAllegroHandController, JointErrorSize)
{
  this->joints = {"joint_1"};

  this->SetUpController();

  // configure failed, 'joints' should be 16
  ASSERT_EQ(
    this->controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(TestAllegroHandController, JointSize)
{
  this->joints.resize(16);

  // Initialize joints vector
  this->joints = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7", "joint_8",
    "joint_9", "joint_10", "joint_11", "joint_12", "joint_13", "joint_14", "joint_15",
    "joint_16"
  };
  this->SetUpController();
  // joint configure correct
  ASSERT_EQ(
    this->controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
}


TEST_F(TestAllegroHandController, ConfigureSuccess)
{
  this->joints = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7", "joint_8",
    "joint_9", "joint_10", "joint_11", "joint_12", "joint_13", "joint_14", "joint_15",
    "joint_16"
  };

  this->SetUpController();
  // configure successful
  ASSERT_EQ(
    controller_->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // check interface configuration

  auto cmd_if_conf = this->controller_->command_interface_configuration();
  EXPECT_EQ(cmd_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  EXPECT_EQ(cmd_if_conf.names.size(), 16);
  std::string cmd_if_conf1 = cmd_if_conf.names[0];
  EXPECT_EQ(cmd_if_conf1, "joint_1/effort");
  auto state_if_conf = this->controller_->state_interface_configuration();
  std::string state_if_conf1 = state_if_conf.names[0];
  EXPECT_EQ(state_if_conf1, "joint_1/position");
  std::string state_if_conf2 = state_if_conf.names[1];
  EXPECT_EQ(state_if_conf2, "joint_1/velocity");
  std::string state_if_conf3 = state_if_conf.names[2];
  EXPECT_EQ(state_if_conf3, "joint_1/effort");
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(TestAllegroHandController, ActivateSuccess)
{
  this->joints = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7", "joint_8",
    "joint_9", "joint_10", "joint_11", "joint_12", "joint_13", "joint_14", "joint_15",
    "joint_16"
  };
  this->SetUpController();

  std::vector<hardware_interface::LoanedCommandInterface> command_ifs;

  std::vector<hardware_interface::LoanedStateInterface> state_ifs;


  for (size_t i = 0; i < this->joints.size(); ++i) {
    hardware_interface::StateInterface joint_pos_state{
      this->joints[i], hardware_interface::HW_IF_POSITION, &joint_states_[3 * i]};
    hardware_interface::StateInterface joint_vel_state{
      this->joints[i], hardware_interface::HW_IF_VELOCITY, &joint_states_[3 * i + 1]};
    hardware_interface::StateInterface joint_eff_state{
      this->joints[i], hardware_interface::HW_IF_EFFORT, &joint_states_[3 * i + 2]};
    hardware_interface::CommandInterface joint_cmd{
      this->joints[i], hardware_interface::HW_IF_EFFORT, &joint_commands_[i]};
    state_ifs.emplace_back(joint_pos_state);
    state_ifs.emplace_back(joint_vel_state);
    state_ifs.emplace_back(joint_eff_state);
    command_ifs.emplace_back(joint_cmd);
    RCLCPP_WARN(
      rclcpp::get_logger("node"), "state %s", state_ifs[i * 3].get_name().c_str());
    RCLCPP_WARN(
      rclcpp::get_logger("node"), "state %s", state_ifs[i * 3 + 1].get_name().c_str());
    RCLCPP_WARN(
      rclcpp::get_logger("node"), "state %s", state_ifs[i * 3 + 2].get_name().c_str());
    RCLCPP_WARN(
      rclcpp::get_logger("node"), "state %s", command_ifs[i].get_name().c_str());
  }

  this->controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  ASSERT_EQ(
    controller_->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(
    this->controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
}
