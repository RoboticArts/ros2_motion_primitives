// Copyright (C) 2025, Robotic Arts
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
//
// Author: Robert Vasquez Zavaleta

#ifndef MOTION_PRIMITIVES__MOTION_PRIMITIVES_H_
#define MOTION_PRIMITIVES__MOTION_PRIMITIVES_H_

#include <future>
#include <mutex>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <motion_primitives_msgs/action/move.hpp>
#include <motion_primitives_msgs/msg/state.hpp>
#include <control_toolbox/pid.hpp>

using Move = motion_primitives_msgs::action::Move;

class MotionPrimitives : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit MotionPrimitives(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  // Lifecycle callbacks
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &);

  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &);

private:

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp_lifecycle::LifecyclePublisher<motion_primitives_msgs::msg::State>::SharedPtr state_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp_action::Server<Move>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  std::string cmd_vel_topic_;
  std::string odom_topic_;
  double update_rate_;
  std::unique_ptr<control_toolbox::Pid> pid_;
  motion_primitives_msgs::msg::State state_;
  double kp_, ki_, kd_;
  double max_linear_speed_, min_linear_speed_, max_angular_speed_, min_angular_speed_;
  double xy_goal_tolerance_;
  double yaw_goal_tolerance_;

  bool is_active_;

  double odom_x, odom_y, odom_a;

  std::future<void> execution_future_;
  std::mutex action_mutex_;
  std::atomic_bool stop_requested_{false};

  control_toolbox::AntiWindupStrategy strategy_;

  void loop_callback();
  void print_transform();
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
  double apply_command_limit(double command, double error, uint8_t axis);
  void publish_cmd_vel(float x, float y, float theta);
  void publish_state(uint8_t type, double setpoint, double input, double output);
  double pid_control(double error);


  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Move::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<Move>> goal_handle);
  void handle_accepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<Move>> goal_handle);
  void execute(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<Move>> goal_handle);
  rcl_interfaces::msg::SetParametersResult on_parameter_change(
    const std::vector<rclcpp::Parameter> & parameters);


};

#endif // MOTION_PRIMITIVES__MOTION_PRIMITIVES_H_