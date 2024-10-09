#include <chrono>

#include "rclcpp/rclcpp.hpp"

#include <visualization_msgs/msg/marker.hpp>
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
class pub_view : public rclcpp::Node
{


public:
  pub_view(std::string name)
  : Node("pub_view")
  {
    marker_pub = this->create_publisher<visualization_msgs::msg::Marker>("Origin", 10);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(10), std::bind(&pub_view::on_timer, this));

    marker.header.frame_id = "gripper_palm_link";


    marker.header.stamp = this->get_clock().get()->now();


    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::ARROW;


    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = 0; marker.pose.position.y = 0; marker.pose.position.z = 0;
    marker.pose.orientation.x = 0; marker.pose.orientation.y = 0; marker.pose.orientation.z = 0;
    marker.pose.orientation.w = 0;
    marker.scale.x = 2.5; marker.scale.y = 2.5; marker.scale.z = 2.5;
    std::cout << "qui3" << std::endl;

    marker.color.r = 1.0; marker.color.g = 0.0; marker.color.b = 0.0; marker.color.a = 0.5;

    frame_timer_ = create_wall_timer(
      std::chrono::milliseconds(10), std::bind(&pub_view::pub_sphere, this));


  }

  void pub_sphere()
  {
    std::cout << "qui3" << std::endl;

    // Update timestamp
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.header.stamp = this->get_clock().get()->now();

    // Update pose
    marker.pose.position.x = 0; marker.pose.position.y = 0; marker.pose.position.z = 0;
    marker.pose.orientation.x = 0; marker.pose.orientation.y = 0; marker.pose.orientation.z = 0;
    marker.pose.orientation.w = 0;

    marker_pub->publish(marker);
  }

private:
  void on_timer()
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

  bool first_pos = false;
  std::vector<double> desired_position_thumb_;
  std::vector<double> desired_position_finger_1_;
  std::vector<double> desired_position_finger_2_;
  std::vector<double> desired_position_finger_3_;

  std::vector<double> current_position_thumb_;
  std::vector<double> current_position_finger_1_;
  std::vector<double> current_position_finger_2_;
  std::vector<double> current_position_finger_3_;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::TimerBase::SharedPtr timer_{nullptr};

  visualization_msgs::msg::Marker marker;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub;
  rclcpp::TimerBase::SharedPtr frame_timer_;


};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::cout << "creo nodo" << std::endl;

  auto node = std::make_shared<pub_view>("gripper_thumb_finger_tip_link");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  RCLCPP_INFO(node->get_logger(), "Ready");
  executor.spin();
  rclcpp::shutdown();

  rclcpp::shutdown();
  return 0;
}
