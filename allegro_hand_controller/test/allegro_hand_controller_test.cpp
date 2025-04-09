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
#include "resource_retriever/retriever.hpp"
#include "controller_interface/controller_interface.hpp"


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
    std::string urdf_;
    ASSERT_TRUE(!filename_.empty() == readFile(filename_, urdf_));

    auto node_options = controller_->define_custom_node_options();
    std::vector<rclcpp::Parameter> parameter_overrides;
    parameter_overrides.push_back(rclcpp::Parameter("joints", joints));
    node_options.parameter_overrides(parameter_overrides);
    const auto result = controller_->init(
      "allegro_hand_controller", urdf_, 100.0, "", node_options);
    ASSERT_EQ(result, controller_interface::return_type::OK);
    controller_->get_node()->set_parameter(rclcpp::Parameter("update_rate", 100));
  }

  bool readFile(const std::string & filename, std::string & contents)
  {
    resource_retriever::Retriever retriever;
    resource_retriever::MemoryResource resource;

    try {
      resource = retriever.get("file://" + filename);
    } catch (resource_retriever::Exception & e) {
      RCLCPP_ERROR(
        rclcpp::get_logger("allegro_hand_test"), "Failed to retrieve file: %s",
        e.what());
      return false;
    }

    contents.assign(resource.data.get(), resource.data.get() + resource.size);
    return true;
  }

protected:
  std::unique_ptr<allegro_hand_controller::AllegroHandController> controller_;

  // dummy joint state values used for tests
  std::vector<std::string> joints;
  std::string controller_params_file;
  std::string filename_;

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
  this->joints = {"joint1"};
  this->filename_ = std::string(TEST_FILES_DIRECTORY) + "/allegro_test_uncorrect.urdf";


  this->SetUpController();

  // configure failed, 'joints' should be 16
  ASSERT_EQ(
    this->controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(TestAllegroHandController, JointSize)
{
  this->joints.resize(16);
  this->joints =
  {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "joint8",
    "joint9", "joint10", "joint11", "joint12", "joint13", "joint14", "joint15",
    "joint16"};
  this->filename_ = std::string(TEST_FILES_DIRECTORY) + "/allegro_test_correct.urdf";

  // Initialize joints vector

  this->SetUpController();
  ASSERT_EQ(
    this->controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
}


TEST_F(TestAllegroHandController, ConfigureSuccess)
{
  this->joints.resize(16);
  this->joints = {
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "joint8",
    "joint9", "joint10", "joint11", "joint12", "joint13", "joint14", "joint15",
    "joint16"};
  this->filename_ = std::string(TEST_FILES_DIRECTORY) + "/allegro_test_correct.urdf";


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
  EXPECT_EQ(cmd_if_conf1, "joint1/effort");
  auto state_if_conf = this->controller_->state_interface_configuration();
  std::string state_if_conf1 = state_if_conf.names[0];
  EXPECT_EQ(state_if_conf1, "joint1/position");
  std::string state_if_conf2 = state_if_conf.names[1];
  EXPECT_EQ(state_if_conf2, "joint1/velocity");
  std::string state_if_conf3 = state_if_conf.names[2];
  EXPECT_EQ(state_if_conf3, "joint1/effort");
  EXPECT_EQ(state_if_conf.type, controller_interface::interface_configuration_type::INDIVIDUAL);
}

TEST_F(TestAllegroHandController, ActivateSuccess)
{
  this->joints =
  {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "joint8",
    "joint9", "joint10", "joint11", "joint12", "joint13", "joint14", "joint15",
    "joint16"};
  this->filename_ = std::string(TEST_FILES_DIRECTORY) + "/allegro_test_correct.urdf";


  this->SetUpController();
// Declaración de las interfaces de estado y comando para las 16 articulaciones

  hardware_interface::StateInterface joint_1_pos_state_{this->joints[0],
    hardware_interface::HW_IF_POSITION, &joint_states_[0]};
  hardware_interface::StateInterface joint_1_vel_state_{this->joints[0],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[1]};
  hardware_interface::StateInterface joint_1_eff_state_{this->joints[0],
    hardware_interface::HW_IF_EFFORT, &joint_states_[2]};
  hardware_interface::CommandInterface joint_1_cmd_{this->joints[0],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[0]};

  hardware_interface::StateInterface joint_2_pos_state_{this->joints[1],
    hardware_interface::HW_IF_POSITION, &joint_states_[3]};
  hardware_interface::StateInterface joint_2_vel_state_{this->joints[1],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[4]};
  hardware_interface::StateInterface joint_2_eff_state_{this->joints[1],
    hardware_interface::HW_IF_EFFORT, &joint_states_[5]};
  hardware_interface::CommandInterface joint_2_cmd_{this->joints[1],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[1]};

  hardware_interface::StateInterface joint_3_pos_state_{this->joints[2],
    hardware_interface::HW_IF_POSITION, &joint_states_[6]};
  hardware_interface::StateInterface joint_3_vel_state_{this->joints[2],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[7]};
  hardware_interface::StateInterface joint_3_eff_state_{this->joints[2],
    hardware_interface::HW_IF_EFFORT, &joint_states_[8]};
  hardware_interface::CommandInterface joint_3_cmd_{this->joints[2],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[2]};

  hardware_interface::StateInterface joint_4_pos_state_{this->joints[3],
    hardware_interface::HW_IF_POSITION, &joint_states_[9]};
  hardware_interface::StateInterface joint_4_vel_state_{this->joints[3],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[10]};
  hardware_interface::StateInterface joint_4_eff_state_{this->joints[3],
    hardware_interface::HW_IF_EFFORT, &joint_states_[11]};
  hardware_interface::CommandInterface joint_4_cmd_{this->joints[3],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[3]};

  hardware_interface::StateInterface joint_5_pos_state_{this->joints[4],
    hardware_interface::HW_IF_POSITION, &joint_states_[12]};
  hardware_interface::StateInterface joint_5_vel_state_{this->joints[4],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[13]};
  hardware_interface::StateInterface joint_5_eff_state_{this->joints[4],
    hardware_interface::HW_IF_EFFORT, &joint_states_[14]};
  hardware_interface::CommandInterface joint_5_cmd_{this->joints[4],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[4]};

  hardware_interface::StateInterface joint_6_pos_state_{this->joints[5],
    hardware_interface::HW_IF_POSITION, &joint_states_[15]};
  hardware_interface::StateInterface joint_6_vel_state_{this->joints[5],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[16]};
  hardware_interface::StateInterface joint_6_eff_state_{this->joints[5],
    hardware_interface::HW_IF_EFFORT, &joint_states_[17]};
  hardware_interface::CommandInterface joint_6_cmd_{this->joints[5],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[5]};

  hardware_interface::StateInterface joint_7_pos_state_{this->joints[6],
    hardware_interface::HW_IF_POSITION, &joint_states_[18]};
  hardware_interface::StateInterface joint_7_vel_state_{this->joints[6],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[19]};
  hardware_interface::StateInterface joint_7_eff_state_{this->joints[6],
    hardware_interface::HW_IF_EFFORT, &joint_states_[20]};
  hardware_interface::CommandInterface joint_7_cmd_{this->joints[6],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[6]};

  hardware_interface::StateInterface joint_8_pos_state_{this->joints[7],
    hardware_interface::HW_IF_POSITION, &joint_states_[21]};
  hardware_interface::StateInterface joint_8_vel_state_{this->joints[7],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[22]};
  hardware_interface::StateInterface joint_8_eff_state_{this->joints[7],
    hardware_interface::HW_IF_EFFORT, &joint_states_[23]};
  hardware_interface::CommandInterface joint_8_cmd_{this->joints[7],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[7]};

  hardware_interface::StateInterface joint_9_pos_state_{this->joints[8],
    hardware_interface::HW_IF_POSITION, &joint_states_[24]};
  hardware_interface::StateInterface joint_9_vel_state_{this->joints[8],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[25]};
  hardware_interface::StateInterface joint_9_eff_state_{this->joints[8],
    hardware_interface::HW_IF_EFFORT, &joint_states_[26]};
  hardware_interface::CommandInterface joint_9_cmd_{this->joints[8],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[8]};

  hardware_interface::StateInterface joint_10_pos_state_{this->joints[9],
    hardware_interface::HW_IF_POSITION, &joint_states_[27]};
  hardware_interface::StateInterface joint_10_vel_state_{this->joints[9],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[28]};
  hardware_interface::StateInterface joint_10_eff_state_{this->joints[9],
    hardware_interface::HW_IF_EFFORT, &joint_states_[29]};
  hardware_interface::CommandInterface joint_10_cmd_{this->joints[9],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[9]};

  hardware_interface::StateInterface joint_11_pos_state_{this->joints[10],
    hardware_interface::HW_IF_POSITION, &joint_states_[30]};
  hardware_interface::StateInterface joint_11_vel_state_{this->joints[10],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[31]};
  hardware_interface::StateInterface joint_11_eff_state_{this->joints[10],
    hardware_interface::HW_IF_EFFORT, &joint_states_[32]};
  hardware_interface::CommandInterface joint_11_cmd_{this->joints[10],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[10]};

  hardware_interface::StateInterface joint_12_pos_state_{this->joints[11],
    hardware_interface::HW_IF_POSITION, &joint_states_[33]};
  hardware_interface::StateInterface joint_12_vel_state_{this->joints[11],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[34]};
  hardware_interface::StateInterface joint_12_eff_state_{this->joints[11],
    hardware_interface::HW_IF_EFFORT, &joint_states_[35]};
  hardware_interface::CommandInterface joint_12_cmd_{this->joints[11],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[11]};

  hardware_interface::StateInterface joint_13_pos_state_{this->joints[12],
    hardware_interface::HW_IF_POSITION, &joint_states_[36]};
  hardware_interface::StateInterface joint_13_vel_state_{this->joints[12],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[37]};
  hardware_interface::StateInterface joint_13_eff_state_{this->joints[12],
    hardware_interface::HW_IF_EFFORT, &joint_states_[38]};
  hardware_interface::CommandInterface joint_13_cmd_{this->joints[12],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[12]};

  hardware_interface::StateInterface joint_14_pos_state_{this->joints[13],
    hardware_interface::HW_IF_POSITION, &joint_states_[39]};
  hardware_interface::StateInterface joint_14_vel_state_{this->joints[13],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[40]};
  hardware_interface::StateInterface joint_14_eff_state_{this->joints[13],
    hardware_interface::HW_IF_EFFORT, &joint_states_[41]};
  hardware_interface::CommandInterface joint_14_cmd_{this->joints[13],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[13]};

  hardware_interface::StateInterface joint_15_pos_state_{this->joints[14],
    hardware_interface::HW_IF_POSITION, &joint_states_[42]};
  hardware_interface::StateInterface joint_15_vel_state_{this->joints[14],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[43]};
  hardware_interface::StateInterface joint_15_eff_state_{this->joints[14],
    hardware_interface::HW_IF_EFFORT, &joint_states_[44]};
  hardware_interface::CommandInterface joint_15_cmd_{this->joints[14],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[14]};

  hardware_interface::StateInterface joint_16_pos_state_{this->joints[15],
    hardware_interface::HW_IF_POSITION, &joint_states_[45]};
  hardware_interface::StateInterface joint_16_vel_state_{this->joints[15],
    hardware_interface::HW_IF_VELOCITY, &joint_states_[46]};
  hardware_interface::StateInterface joint_16_eff_state_{this->joints[15],
    hardware_interface::HW_IF_EFFORT, &joint_states_[47]};
  hardware_interface::CommandInterface joint_16_cmd_{this->joints[15],
    hardware_interface::HW_IF_EFFORT, &joint_commands_[15]};

// Añadir las interfaces de comando a command_ifs
  std::vector<hardware_interface::LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(joint_1_cmd_);
  command_ifs.emplace_back(joint_2_cmd_);
  command_ifs.emplace_back(joint_3_cmd_);
  command_ifs.emplace_back(joint_4_cmd_);
  command_ifs.emplace_back(joint_5_cmd_);
  command_ifs.emplace_back(joint_6_cmd_);
  command_ifs.emplace_back(joint_7_cmd_);
  command_ifs.emplace_back(joint_8_cmd_);
  command_ifs.emplace_back(joint_9_cmd_);
  command_ifs.emplace_back(joint_10_cmd_);
  command_ifs.emplace_back(joint_11_cmd_);
  command_ifs.emplace_back(joint_12_cmd_);
  command_ifs.emplace_back(joint_13_cmd_);
  command_ifs.emplace_back(joint_14_cmd_);
  command_ifs.emplace_back(joint_15_cmd_);
  command_ifs.emplace_back(joint_16_cmd_);

// Añadir las interfaces de estado a state_ifs
  std::vector<hardware_interface::LoanedStateInterface> state_ifs;
  state_ifs.emplace_back(joint_1_pos_state_);
  state_ifs.emplace_back(joint_1_vel_state_);
  state_ifs.emplace_back(joint_1_eff_state_);
  state_ifs.emplace_back(joint_2_pos_state_);
  state_ifs.emplace_back(joint_2_vel_state_);
  state_ifs.emplace_back(joint_2_eff_state_);
  state_ifs.emplace_back(joint_3_pos_state_);
  state_ifs.emplace_back(joint_3_vel_state_);
  state_ifs.emplace_back(joint_3_eff_state_);
  state_ifs.emplace_back(joint_4_pos_state_);
  state_ifs.emplace_back(joint_4_vel_state_);
  state_ifs.emplace_back(joint_4_eff_state_);
  state_ifs.emplace_back(joint_5_pos_state_);
  state_ifs.emplace_back(joint_5_vel_state_);
  state_ifs.emplace_back(joint_5_eff_state_);
  state_ifs.emplace_back(joint_6_pos_state_);
  state_ifs.emplace_back(joint_6_vel_state_);
  state_ifs.emplace_back(joint_6_eff_state_);
  state_ifs.emplace_back(joint_7_pos_state_);
  state_ifs.emplace_back(joint_7_vel_state_);
  state_ifs.emplace_back(joint_7_eff_state_);
  state_ifs.emplace_back(joint_8_pos_state_);
  state_ifs.emplace_back(joint_8_vel_state_);
  state_ifs.emplace_back(joint_8_eff_state_);
  state_ifs.emplace_back(joint_9_pos_state_);
  state_ifs.emplace_back(joint_9_vel_state_);
  state_ifs.emplace_back(joint_9_eff_state_);
  state_ifs.emplace_back(joint_10_pos_state_);
  state_ifs.emplace_back(joint_10_vel_state_);
  state_ifs.emplace_back(joint_10_eff_state_);
  state_ifs.emplace_back(joint_11_pos_state_);
  state_ifs.emplace_back(joint_11_vel_state_);
  state_ifs.emplace_back(joint_11_eff_state_);
  state_ifs.emplace_back(joint_12_pos_state_);
  state_ifs.emplace_back(joint_12_vel_state_);
  state_ifs.emplace_back(joint_12_eff_state_);
  state_ifs.emplace_back(joint_13_pos_state_);
  state_ifs.emplace_back(joint_13_vel_state_);
  state_ifs.emplace_back(joint_13_eff_state_);
  state_ifs.emplace_back(joint_14_pos_state_);
  state_ifs.emplace_back(joint_14_vel_state_);
  state_ifs.emplace_back(joint_14_eff_state_);
  state_ifs.emplace_back(joint_15_pos_state_);
  state_ifs.emplace_back(joint_15_vel_state_);
  state_ifs.emplace_back(joint_15_eff_state_);
  state_ifs.emplace_back(joint_16_pos_state_);
  state_ifs.emplace_back(joint_16_vel_state_);
  state_ifs.emplace_back(joint_16_eff_state_);

  controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));

  ASSERT_EQ(
    controller_->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(
    this->controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  controller_->release_interfaces();
}
