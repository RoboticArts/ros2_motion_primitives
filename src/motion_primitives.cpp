#include "ros2_motion_primitives/motion_primitives.h"

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

MotionPrimitives::MotionPrimitives(const rclcpp::NodeOptions & options):
  rclcpp_lifecycle::LifecycleNode("motion_primitives_node", options)
{
  this->declare_parameter<std::string>("cmd_vel", "cmd_vel");
  this->declare_parameter<std::string>("odom", "odom");
  this->declare_parameter<std::string>("base_frame_id", "base_link");
  this->declare_parameter<std::string>("odom_frame_id", "odom");
  RCLCPP_INFO(get_logger(), "Lifecycle MotionPrimitives created");
}

CallbackReturn MotionPrimitives::on_configure(const rclcpp_lifecycle::State &)
{
  
  this->get_parameter("cmd_vel", cmd_vel_topic_);
  this->get_parameter("odom", odom_topic_);
  this->get_parameter("base_frame_id", base_frame_id_);
  this->get_parameter("odom_frame_id", odom_frame_id_);

  RCLCPP_INFO(get_logger(), "Parameters loaded:");
  RCLCPP_INFO(get_logger(), "  cmd_vel: %s", cmd_vel_topic_.c_str());
  RCLCPP_INFO(get_logger(), "  odom: %s", odom_topic_.c_str());
  RCLCPP_INFO(get_logger(), "  odom_frame_id: %s", odom_frame_id_.c_str());
  RCLCPP_INFO(get_logger(), "  base_frame_id: %s", base_frame_id_.c_str());

  pub_ = this->create_publisher<std_msgs::msg::String>(cmd_vel_topic_, 10);

  timer_ = this->create_wall_timer(
    std::chrono::seconds(1),
    [this](){  publish_message(); });

  return CallbackReturn::SUCCESS;
}

CallbackReturn MotionPrimitives::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "on_activate() called");
  pub_->on_activate();
  return CallbackReturn::SUCCESS;

}

CallbackReturn MotionPrimitives::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "on_deactivate() called");
  pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MotionPrimitives::on_cleanup(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "on_cleanup() called");
  pub_.reset();
  timer_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MotionPrimitives::on_shutdown(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "on_shutdown() called");
  return CallbackReturn::SUCCESS;
}

void MotionPrimitives::publish_message()
{
  if (pub_ && pub_->is_activated()){
    auto msg = std_msgs::msg::String();
    msg.data = "Hello world from Lyfecycle";
    pub_->publish(msg);
  }
}