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
#include <chrono>
#include <memory>
#include <string>

#include "interactive_markers/interactive_marker_server.hpp"
#include "interactive_markers/menu_handler.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/transform_datatypes.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/interactive_marker.hpp"
#include "visualization_msgs/msg/interactive_marker_control.hpp"
#include "visualization_msgs/msg/interactive_marker_feedback.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "sensor_msgs/msg/joint_state.hpp"
#include "allegro_msgs/msg/move_fingertip_cmd.hpp"

using std::placeholders::_1;

namespace interactive_marker_tutorials
{

class BasicControlsNode : public rclcpp::Node
{
public:
  explicit BasicControlsNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~BasicControlsNode() = default;

  inline void
  applyChanges()
  {
    server_->applyChanges();
  }

  visualization_msgs::msg::Marker
  makeBox(const visualization_msgs::msg::InteractiveMarker & msg);

  visualization_msgs::msg::InteractiveMarkerControl &
  makeBoxControl(visualization_msgs::msg::InteractiveMarker & msg);

  void
  make6DofMarker(
    bool fixed, std::string frame_name, unsigned int interaction_mode,
    const tf2::Vector3 & position, bool show_6dof);

  void
  makeButtonMarker(const tf2::Vector3 & position);

private:
  void
  frameCallback();

  void
  processFeedbackThumb(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback);

  void
  processFeedbackFinger1(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback);

  void
  processFeedbackFinger2(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback);

  void
  processFeedbackFinger3(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback);

  void
  processButtonFeedback(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback);

  void
  alignMarker(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback);

  void on_timer();

  rclcpp::Publisher<allegro_msgs::msg::MoveFingertipCmd>::SharedPtr publisher_;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  rclcpp::TimerBase::SharedPtr timer_{nullptr};
  std::vector<double> desired_position_thumb_;
  std::vector<double> desired_position_finger_1_;
  std::vector<double> desired_position_finger_2_;
  std::vector<double> desired_position_finger_3_;

  std::vector<double> current_position_thumb_;
  std::vector<double> current_position_finger_1_;
  std::vector<double> current_position_finger_2_;
  std::vector<double> current_position_finger_3_;

  bool first_pos = false;

  std::unique_ptr<interactive_markers::InteractiveMarkerServer> server_;
  interactive_markers::MenuHandler menu_handler_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr frame_timer_;
};  // class BasicControlsNode

BasicControlsNode::BasicControlsNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("basic_controls", options),
  menu_handler_()
{
  server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
    "basic_controls",
    get_node_base_interface(),
    get_node_clock_interface(),
    get_node_logging_interface(),
    get_node_topics_interface(),
    get_node_services_interface());

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  desired_position_thumb_.resize(3);
  desired_position_finger_1_.resize(3);
  desired_position_finger_2_.resize(3);
  desired_position_finger_3_.resize(3);

  current_position_thumb_.resize(3);
  current_position_finger_1_.resize(3);
  current_position_finger_2_.resize(3);
  current_position_finger_3_.resize(3);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10), std::bind(&BasicControlsNode::on_timer, this));
  // create a timer to update the published transforms
  frame_timer_ = create_wall_timer(
    std::chrono::milliseconds(10), std::bind(&BasicControlsNode::frameCallback, this));
}

visualization_msgs::msg::Marker
BasicControlsNode::makeBox(const visualization_msgs::msg::InteractiveMarker & msg)
{
  visualization_msgs::msg::Marker marker;

  marker.type = visualization_msgs::msg::Marker::CUBE;
  marker.scale.x = msg.scale * 0.45;
  marker.scale.y = msg.scale * 0.45;
  marker.scale.z = msg.scale * 0.45;
  marker.color.r = 0.5;
  marker.color.g = 0.5;
  marker.color.b = 0.5;
  marker.color.a = 1.0;

  return marker;
}

void BasicControlsNode::on_timer()
{
  geometry_msgs::msg::TransformStamped transformStamped;

  transformStamped = tf_buffer_->lookupTransform(
    "gripper_palm_link", "gripper_thumb_finger_tip_link",
    tf2::TimePointZero, tf2::durationFromSec(5.0));

  current_position_thumb_[0] = transformStamped.transform.translation.x;
  current_position_thumb_[1] = transformStamped.transform.translation.y;
  current_position_thumb_[2] = transformStamped.transform.translation.z;

  transformStamped = tf_buffer_->lookupTransform(
    "gripper_palm_link", "gripper_finger_1_tip_link",
    tf2::TimePointZero, tf2::durationFromSec(5.0));

  current_position_finger_1_[0] = transformStamped.transform.translation.x;
  current_position_finger_1_[1] = transformStamped.transform.translation.y;
  current_position_finger_1_[2] = transformStamped.transform.translation.z;

  transformStamped = tf_buffer_->lookupTransform(
    "gripper_palm_link", "gripper_finger_2_tip_link",
    tf2::TimePointZero, tf2::durationFromSec(5.0));

  current_position_finger_2_[0] = transformStamped.transform.translation.x;
  current_position_finger_2_[1] = transformStamped.transform.translation.y;
  current_position_finger_2_[2] = transformStamped.transform.translation.z;

  transformStamped = tf_buffer_->lookupTransform(
    "gripper_palm_link", "gripper_finger_3_tip_link",
    tf2::TimePointZero, tf2::durationFromSec(5.0));

  current_position_finger_3_[0] = transformStamped.transform.translation.x;
  current_position_finger_3_[1] = transformStamped.transform.translation.y;
  current_position_finger_3_[2] = transformStamped.transform.translation.z;

  first_pos = true;
}


visualization_msgs::msg::InteractiveMarkerControl &
BasicControlsNode::makeBoxControl(visualization_msgs::msg::InteractiveMarker & msg)
{
  visualization_msgs::msg::InteractiveMarkerControl control;
  control.always_visible = true;
  control.markers.push_back(makeBox(msg));
  msg.controls.push_back(control);

  return msg.controls.back();
}

void
BasicControlsNode::frameCallback()
{
  static uint32_t counter = 0;

  if (!tf_broadcaster_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(shared_from_this());
  }

  tf2::TimePoint tf_time_point(std::chrono::nanoseconds(this->get_clock()->now().nanoseconds()));

  tf2::Stamped<tf2::Transform> transform;
  transform.stamp_ = tf_time_point;
  transform.frame_id_ = "gripper_thumb_finger_tip_link";
  transform.setOrigin(tf2::Vector3(0.0, 0.0, sin(static_cast<double>(counter) / 140.0) * 2.0));
  transform.setRotation(tf2::Quaternion(0.0, 0.0, 0.0, 1.0));

  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg = tf2::toMsg(transform);
  transform_msg.child_frame_id = "moving_frame";
  tf_broadcaster_->sendTransform(transform_msg);

  transform.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
  tf2::Quaternion quat;
  quat.setRPY(0.0, static_cast<double>(counter) / 140.0, 0.0);
  transform.setRotation(quat);
  transform_msg = tf2::toMsg(transform);
  transform_msg.child_frame_id = "rotating_frame";
  tf_broadcaster_->sendTransform(transform_msg);

  counter++;
}
void
BasicControlsNode::processButtonFeedback(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
{
  if (feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP) {
    auto message = allegro_msgs::msg::MoveFingertipCmd();
    message.gripper_thumb_finger_tip_link.data.push_back(desired_position_thumb_[0]);
    message.gripper_thumb_finger_tip_link.data.push_back(desired_position_thumb_[1]);
    message.gripper_thumb_finger_tip_link.data.push_back(desired_position_thumb_[2]);
    message.gripper_finger_1_tip_link.data.push_back(desired_position_finger_1_[0]);
    message.gripper_finger_1_tip_link.data.push_back(desired_position_finger_1_[1]);
    message.gripper_finger_1_tip_link.data.push_back(desired_position_finger_1_[2]);
    message.gripper_finger_2_tip_link.data.push_back(desired_position_finger_2_[0]);
    message.gripper_finger_2_tip_link.data.push_back(desired_position_finger_2_[1]);
    message.gripper_finger_2_tip_link.data.push_back(desired_position_finger_2_[2]);
    message.gripper_finger_3_tip_link.data.push_back(desired_position_finger_3_[0]);
    message.gripper_finger_3_tip_link.data.push_back(desired_position_finger_3_[1]);
    message.gripper_finger_3_tip_link.data.push_back(desired_position_finger_3_[2]);

    publisher_->publish(message);
  }

  server_->applyChanges();
}

void
BasicControlsNode::processFeedbackThumb(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
{
  if (feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
    desired_position_thumb_[0] = feedback->pose.position.x;
    desired_position_thumb_[1] = feedback->pose.position.y;
    desired_position_thumb_[2] = feedback->pose.position.z;

    if (desired_position_thumb_[0] > 0.09) {
      desired_position_thumb_[0] = 0.09;
    } else if (desired_position_thumb_[0] < 0.0) {
      desired_position_thumb_[0] = 0.0;
    }

    if (desired_position_thumb_[1] > -0.075) {
      desired_position_thumb_[1] = -0.075;
    } else if (desired_position_thumb_[1] < -0.15) {
      desired_position_thumb_[1] = -0.15;
    }

    if (desired_position_thumb_[2] > 0.01) {
      desired_position_thumb_[2] = 0.01;
    } else if (desired_position_thumb_[2] < -0.07) {
      desired_position_thumb_[2] = -0.07;
    }

  }

  server_->applyChanges();
}


void
BasicControlsNode::processFeedbackFinger1(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
{
  if (feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
    desired_position_finger_1_[0] = feedback->pose.position.x;
    desired_position_finger_1_[1] = feedback->pose.position.y;
    desired_position_finger_1_[2] = feedback->pose.position.z;

    if (desired_position_finger_1_[0] > 0.117) {
      desired_position_finger_1_[0] = 0.117;
    } else if (desired_position_finger_1_[0] < -0.005) {
      desired_position_finger_1_[0] = -0.005;
    }

    if (desired_position_finger_1_[1] > 0.0) {
      desired_position_finger_1_[1] = 0.0;
    } else if (desired_position_finger_1_[1] < -0.1) {
      desired_position_finger_1_[1] = -0.1;
    }

    if (desired_position_finger_1_[2] > 0.13) {
      desired_position_finger_1_[2] = 0.13;
    } else if (desired_position_finger_1_[2] < -0.04) {
      desired_position_finger_1_[2] = -0.04;
    }
  }

  server_->applyChanges();
}


void
BasicControlsNode::processFeedbackFinger2(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
{
  if (feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
    desired_position_finger_2_[0] = feedback->pose.position.x;
    desired_position_finger_2_[1] = feedback->pose.position.y;
    desired_position_finger_2_[2] = feedback->pose.position.z;


    if (desired_position_finger_2_[0] > 0.117) {
      desired_position_finger_2_[0] = 0.117;
    } else if (desired_position_finger_2_[0] < -0.005) {
      desired_position_finger_2_[0] = -0.005;
    }

    if (desired_position_finger_2_[1] > 0.02) {
      desired_position_finger_2_[1] = 0.02;
    } else if (desired_position_finger_2_[1] < -0.02) {
      desired_position_finger_2_[1] = -0.02;
    }

    if (desired_position_finger_2_[2] > 0.13) {
      desired_position_finger_2_[2] = 0.13;
    } else if (desired_position_finger_2_[2] < -0.04) {
      desired_position_finger_2_[2] = -0.04;
    }
  }
  server_->applyChanges();
}


void
BasicControlsNode::processFeedbackFinger3(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
{
  if (feedback->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE) {
    desired_position_finger_3_[0] = feedback->pose.position.x;
    desired_position_finger_3_[1] = feedback->pose.position.y;
    desired_position_finger_3_[2] = feedback->pose.position.z;

    if (desired_position_finger_3_[0] > 0.117) {
      desired_position_finger_3_[0] = 0.117;
    } else if (desired_position_finger_3_[0] < -0.005) {
      desired_position_finger_3_[0] = -0.005;
    }

    if (desired_position_finger_3_[1] > 0.09) {
      desired_position_finger_3_[1] = 0.09;
    } else if (desired_position_finger_3_[1] < 0.03) {
      desired_position_finger_3_[1] = 0.03;
    }

    if (desired_position_finger_3_[2] > 0.13) {
      desired_position_finger_3_[2] = 0.13;
    } else if (desired_position_finger_3_[2] < -0.04) {
      desired_position_finger_3_[2] = -0.04;
    }
  }
  server_->applyChanges();
}

void
BasicControlsNode::alignMarker(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & feedback)
{
  geometry_msgs::msg::Pose pose = feedback->pose;

  pose.position.x = round(pose.position.x - 0.5) + 0.5;
  pose.position.y = round(pose.position.y - 0.5) + 0.5;

  std::ostringstream oss;
  oss << feedback->marker_name << ":" <<
    " aligning position = " <<
    feedback->pose.position.x <<
    ", " << feedback->pose.position.y <<
    ", " << feedback->pose.position.z <<
    " to " <<
    pose.position.x <<
    ", " << pose.position.y <<
    ", " << pose.position.z;
  RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());

  server_->setPose(feedback->marker_name, pose);
  server_->applyChanges();
}

void
BasicControlsNode::make6DofMarker(
  bool, std::string frame_name, unsigned int interaction_mode,
  const tf2::Vector3 &,
  bool show_6dof)
{
  while (!first_pos) {
    rclcpp::spin_some(this->get_node_base_interface());
  }

  visualization_msgs::msg::InteractiveMarker int_marker;
  int_marker.header.frame_id = "gripper_palm_link";

  if (frame_name == "gripper_thumb_finger_tip_link") {
    int_marker.pose.position.x = current_position_thumb_[0];
    int_marker.pose.position.y = current_position_thumb_[1];
    int_marker.pose.position.z = current_position_thumb_[2];
    desired_position_thumb_[0] = current_position_thumb_[0];
    desired_position_thumb_[1] = current_position_thumb_[1];
    desired_position_thumb_[2] = current_position_thumb_[2];
  } else if (frame_name == "gripper_finger_1_tip_link") {
    int_marker.pose.position.x = current_position_finger_1_[0];
    int_marker.pose.position.y = current_position_finger_1_[1];
    int_marker.pose.position.z = current_position_finger_1_[2];
    desired_position_finger_1_[0] = current_position_finger_1_[0];
    desired_position_finger_1_[1] = current_position_finger_1_[1];
    desired_position_finger_1_[2] = current_position_finger_1_[2];
  } else if (frame_name == "gripper_finger_2_tip_link") {
    int_marker.pose.position.x = current_position_finger_2_[0];
    int_marker.pose.position.y = current_position_finger_2_[1];
    int_marker.pose.position.z = current_position_finger_2_[2];
    desired_position_finger_2_[0] = current_position_finger_2_[0];
    desired_position_finger_2_[1] = current_position_finger_2_[1];
    desired_position_finger_2_[2] = current_position_finger_2_[2];
  } else if (frame_name == "gripper_finger_3_tip_link") {
    int_marker.pose.position.x = current_position_finger_3_[0];
    int_marker.pose.position.y = current_position_finger_3_[1];
    int_marker.pose.position.z = current_position_finger_3_[2];
    desired_position_finger_3_[0] = current_position_finger_3_[0];
    desired_position_finger_3_[1] = current_position_finger_3_[1];
    desired_position_finger_3_[2] = current_position_finger_3_[2];
  }

  int_marker.scale = 0.05;

  int_marker.name = frame_name;
  int_marker.description = frame_name;

  // insert a box
  makeBoxControl(int_marker);
  int_marker.controls[0].interaction_mode = interaction_mode;

  visualization_msgs::msg::InteractiveMarkerControl control;

  if (show_6dof) {
    tf2::Quaternion orien(1.0, 0.0, 0.0, 1.0);
    orien.normalize();
    control.orientation = tf2::toMsg(orien);
    control.name = "move_x";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);

    orien = tf2::Quaternion(0.0, 1.0, 0.0, 1.0);
    orien.normalize();
    control.orientation = tf2::toMsg(orien);
    control.name = "move_z";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);

    orien = tf2::Quaternion(0.0, 0.0, 1.0, 1.0);
    orien.normalize();
    control.orientation = tf2::toMsg(orien);
    control.name = "move_y";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    int_marker.controls.push_back(control);
  }

  server_->insert(int_marker);
  if (frame_name == "gripper_thumb_finger_tip_link") {
    server_->setCallback(
      int_marker.name,
      std::bind(&BasicControlsNode::processFeedbackThumb, this, _1));
  } else if (frame_name == "gripper_finger_1_tip_link") {
    server_->setCallback(
      int_marker.name,
      std::bind(&BasicControlsNode::processFeedbackFinger1, this, _1));
  } else if (frame_name == "gripper_finger_2_tip_link") {
    server_->setCallback(
      int_marker.name,
      std::bind(&BasicControlsNode::processFeedbackFinger2, this, _1));
  } else if (frame_name == "gripper_finger_3_tip_link") {
    server_->setCallback(
      int_marker.name,
      std::bind(&BasicControlsNode::processFeedbackFinger3, this, _1));
  }

  if (interaction_mode != visualization_msgs::msg::InteractiveMarkerControl::NONE) {
    menu_handler_.apply(*server_, int_marker.name);
  }
}

void
BasicControlsNode::makeButtonMarker(const tf2::Vector3 &)
{
  publisher_ = this->create_publisher<allegro_msgs::msg::MoveFingertipCmd>(
    "allegroHand/fingertip_cmd",
    10);

  visualization_msgs::msg::InteractiveMarker int_marker;
  int_marker.header.frame_id = "gripper_palm_link";
  int_marker.pose.position.x = 0.0;
  int_marker.pose.position.y = -0.25;
  int_marker.pose.position.z = 0.0;
  int_marker.scale = 0.1;

  int_marker.name = "button";
  int_marker.description = "Button_Send_Command";

  visualization_msgs::msg::InteractiveMarkerControl control;

  control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::BUTTON;
  control.name = "button_control";

  visualization_msgs::msg::Marker marker = makeBox(int_marker);
  control.markers.push_back(marker);
  control.always_visible = true;
  int_marker.controls.push_back(control);

  server_->insert(int_marker);
  server_->setCallback(
    int_marker.name,
    std::bind(&BasicControlsNode::processButtonFeedback, this, _1));
}
}  // namespace interactive_marker_tutorials

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto basic_controls = std::make_shared<interactive_marker_tutorials::BasicControlsNode>();

  tf2::Vector3 position(-3, 3, 0);
  basic_controls->make6DofMarker(
    false, "gripper_thumb_finger_tip_link",
    visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D, position, true);
  position = tf2::Vector3(0, 3, 0);
  basic_controls->make6DofMarker(
    true, "gripper_finger_1_tip_link",
    visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D, position, true);
  position = tf2::Vector3(-3, 0, 0);
  basic_controls->make6DofMarker(
    false, "gripper_finger_2_tip_link",
    visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D, position, true);
  position = tf2::Vector3(0, 0, 0);
  basic_controls->make6DofMarker(
    false, "gripper_finger_3_tip_link",
    visualization_msgs::msg::InteractiveMarkerControl::MOVE_ROTATE_3D, position, true);
  position = tf2::Vector3(0, 0, 0);

  basic_controls->makeButtonMarker(position);

  basic_controls->applyChanges();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(basic_controls);
  RCLCPP_INFO(basic_controls->get_logger(), "Ready");
  executor.spin();
  rclcpp::shutdown();

  return 0;
}
