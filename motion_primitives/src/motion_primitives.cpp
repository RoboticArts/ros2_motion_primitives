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

#include "motion_primitives/motion_primitives.h"

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using Move = motion_primitives_msgs::action::Move;

MotionPrimitives::MotionPrimitives(const rclcpp::NodeOptions & options):
  rclcpp_lifecycle::LifecycleNode("motion_primitives_node", options)
{
  this->declare_parameter<std::string>("cmd_vel", "cmd_vel");
  this->declare_parameter<std::string>("odom", "odom");
  this->declare_parameter<double>("update_rate", 20.0);
  this->declare_parameter<double>("pid.kp", 1.0);
  this->declare_parameter<double>("pid.ki", 0.0);
  this->declare_parameter<double>("pid.kd", 0.0);
  this->declare_parameter<double>("max_linear_speed", 0.3);
  this->declare_parameter<double>("min_linear_speed", -0.3);
  this->declare_parameter<double>("max_angular_speed", 0.6);
  this->declare_parameter<double>("min_angular_speed", -0.6);
  this->declare_parameter<double>("xy_goal_tolerance", 0.01);
  this->declare_parameter<double>("yaw_goal_tolerance", 0.01);
  RCLCPP_INFO(get_logger(), "Lifecycle MotionPrimitives created");
}

CallbackReturn MotionPrimitives::on_configure(const rclcpp_lifecycle::State &)
{

  this->get_parameter("cmd_vel", cmd_vel_topic_);
  this->get_parameter("odom", odom_topic_);
  this->get_parameter("update_rate", update_rate_);
  this->get_parameter("pid.kp", kp_);
  this->get_parameter("pid.ki", ki_);
  this->get_parameter("pid.kd", kd_);
  this->get_parameter("max_linear_speed", max_linear_speed_);
  this->get_parameter("min_linear_speed", min_linear_speed_);
  this->get_parameter("max_angular_speed", max_angular_speed_);
  this->get_parameter("min_angular_speed", min_angular_speed_);
  this->get_parameter("xy_goal_tolerance", xy_goal_tolerance_);
  this->get_parameter("yaw_goal_tolerance", yaw_goal_tolerance_);

  RCLCPP_INFO(get_logger(), "Parameters loaded:");
  RCLCPP_INFO(get_logger(), "  cmd_vel: %s", cmd_vel_topic_.c_str());
  RCLCPP_INFO(get_logger(), "  odom: %s", odom_topic_.c_str());
  RCLCPP_INFO(get_logger(), "  update_rate: %2.f", update_rate_);
  RCLCPP_INFO(get_logger(), "  pid.kp: %2.f", kp_);
  RCLCPP_INFO(get_logger(), "  pid.ki: %2.f", ki_);
  RCLCPP_INFO(get_logger(), "  pid.kd: %2.f", kd_);
  RCLCPP_INFO(get_logger(), "  xy_goal_tolerance: %2.f", xy_goal_tolerance_);
  RCLCPP_INFO(get_logger(), "  yaw_goal_tolerance: %2.f", yaw_goal_tolerance_);

  is_active_ = false;

  // Command velocity publisher
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_topic_, 10);
  
  // PID state publisher. Topic name relative to node name
  state_pub_ = this->create_publisher<motion_primitives_msgs::msg::State>("~/state", 10);

  // Odom subscriber
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 10,
      std::bind(&MotionPrimitives::odom_callback, this, std::placeholders::_1));
  
  // Action server
  action_server_ = rclcpp_action::create_server<Move>(
      this->shared_from_this(),
      "move",
      std::bind(&MotionPrimitives::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&MotionPrimitives::handle_cancel, this,std::placeholders::_1),
      std::bind(&MotionPrimitives::handle_accepted, this, std::placeholders::_1)
    );
  
  param_callback_handle_ = this->add_on_set_parameters_callback(
    std::bind(&MotionPrimitives::on_parameter_change, this, std::placeholders::_1));

  // TF subscriber
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  odom_x = 0.0;
  odom_y = 0.0;
  odom_a = 0.0;

  const double inf = std::numeric_limits<double>::infinity();
  strategy_.type = control_toolbox::AntiWindupStrategy::CONDITIONAL_INTEGRATION;

  pid_ = std::make_unique<control_toolbox::Pid>(
      kp_, ki_, kd_, inf, -inf, strategy_);

  return CallbackReturn::SUCCESS;
}

CallbackReturn MotionPrimitives::on_activate(const rclcpp_lifecycle::State &)
{
  is_active_ = true;
  RCLCPP_INFO(get_logger(), "on_activate() called");

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    [this](){  loop_callback(); });

  cmd_vel_pub_->on_activate();
  state_pub_->on_activate();
  return CallbackReturn::SUCCESS;

}

CallbackReturn MotionPrimitives::on_deactivate(const rclcpp_lifecycle::State &)
{
  is_active_ = false;
  RCLCPP_INFO(get_logger(), "on_deactivate() called");

  stop_requested_ = true;
  if (execution_future_.valid())
    execution_future_.wait();

  timer_.reset();
  cmd_vel_pub_->on_deactivate();
  state_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MotionPrimitives::on_cleanup(const rclcpp_lifecycle::State &)
{
  is_active_ = false;
  RCLCPP_INFO(get_logger(), "on_cleanup() called");
  cmd_vel_pub_.reset();
  state_pub_.reset();
  odom_sub_.reset();
  timer_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MotionPrimitives::on_shutdown(const rclcpp_lifecycle::State &)
{

  is_active_ = false;
  RCLCPP_INFO(get_logger(), "on_shutdown() called");
  return CallbackReturn::SUCCESS;
}

void MotionPrimitives::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg){

  if (is_active_){

    odom_x = msg->pose.pose.position.x;
    odom_y = msg->pose.pose.position.y;

    tf2::Quaternion q(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w);

    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    odom_a = yaw;

    //RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
    //  "Odom: x=%.2f, y=%.2f, yaw=%.1f°", odom_x, odom_y, odom_a * 180.0 / M_PI);

  }
}

  // Action Server: Handle goal

  rclcpp_action::GoalResponse MotionPrimitives::handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const Move::Goal> goal)
  {
    (void)uuid;
    RCLCPP_INFO(get_logger(), "Goal received: %f meters", goal->target);

    if (!is_active_) {
      RCLCPP_WARN(get_logger(), "Nodo inactive: goal rejected");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // Action Server: Handle cancel

  rclcpp_action::CancelResponse MotionPrimitives::handle_cancel(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<Move>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Cancel requested");
    (void)goal_handle;
    std::scoped_lock lock(action_mutex_);
    stop_requested_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // Action Server: Handle accepted

  void MotionPrimitives::handle_accepted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<Move>> goal_handle)
  {
    // Ensure there are no simultaneous executions
    std::scoped_lock lock(action_mutex_);
    stop_requested_ = false;

    // If an action is already running, wait for it to finish
    if (execution_future_.valid())
      execution_future_.wait();

    // Launch asynchronous execution (safe, not detached)
    execution_future_ = std::async(std::launch::async,
      [this, goal_handle]() { this->execute(goal_handle); });

  }


  // Action Server: Execute

  void MotionPrimitives::execute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<Move>> goal_handle)
  {
    auto feedback = std::make_shared<Move::Feedback>();
    auto result = std::make_shared<Move::Result>();

    result->success = false;
    result->message = "Goal not reached";

    rclcpp::Rate loop_rate(update_rate_);
    auto goal = goal_handle->get_goal();
    double setpoint = goal->target;
    uint8_t axis = goal->type;
    double speed = goal->speed;
    double input = 0.0;
    double error = setpoint - input;
    std::array<double, 3> command = {0.0, 0.0, 0.0};
    std::array<double, 3> command_limited = {0.0, 0.0, 0.0};
    std::array<double,3> goal_tolerance = {xy_goal_tolerance_, xy_goal_tolerance_, yaw_goal_tolerance_};
    std::array<double,3> current_odom = {odom_x, odom_y, odom_a};
    std::array<double,3> init_odom = {odom_x, odom_y, odom_a};
    rclcpp::Duration dt = rclcpp::Duration::from_seconds(1.0 / update_rate_);
    
    auto normalize_angle = [](double angle){
        while (angle > M_PI)  angle -= 2*M_PI;
        while (angle < -M_PI) angle += 2*M_PI;
        return angle;
    };

    // Select the maximum speed based on the motion axis
    double u_limit = axis == Move::Goal::THETA
        ? max_angular_speed_
        : max_linear_speed_;
    
    // Limit the PID output to the requested speed, if specified
    u_limit = speed > 0.0 
        ? std::min(speed, u_limit) 
        : u_limit;

    strategy_.type = control_toolbox::AntiWindupStrategy::CONDITIONAL_INTEGRATION;

    // Set gains before execute PID control
    control_toolbox::Pid::Gains gains(
      kp_, ki_, kd_,
      u_limit, -u_limit,
      strategy_);

    // Apply new gains to the PID controller
    pid_->set_gains(gains);
    pid_->reset();
    
    // Print current gains
    RCLCPP_INFO(get_logger(), "Executing PID control with kp: %.2f ki: %.2f kd: %.2f",
      pid_->get_gains().p_gain_, pid_->get_gains().i_gain_, pid_->get_gains().d_gain_);

    // Reaching time when robot is inside goal tolerance
    rclcpp::Time inside_since = this->now();
    rclcpp::Duration stable_time = rclcpp::Duration::from_seconds(1.0);

    while (rclcpp::ok()){

      // Check if action is not canceled or node is inactive
      if (goal_handle->is_canceling()){
        goal_handle->canceled(result);
        RCLCPP_INFO(get_logger(), "Goal preempted");
        return;
      }
      if (!is_active_){
        RCLCPP_WARN(get_logger(), "Inactive node during the execution");
        goal_handle->abort(result);
        return;
      }

      current_odom = {odom_x, odom_y, odom_a};
      
      double dx = current_odom[0] - init_odom[0];
      double dy = current_odom[1] - init_odom[1];
      double yaw0 = init_odom[2];

      // Inverse rotation matrix. Get local frame
      double dx_local =  cos(yaw0) * dx + sin(yaw0) * dy;
      double dy_local = -sin(yaw0) * dx + cos(yaw0) * dy;
      double yaw_local = normalize_angle(current_odom[2] - init_odom[2]);

      if (axis == Move::Goal::X)
          input = dx_local;
      else if (axis == Move::Goal::Y)
          input = dy_local;
      else if (axis == Move::Goal::THETA)
          input = yaw_local;

      error = setpoint - input;
      command[axis] = pid_->compute_command(error, dt);

      command_limited[axis] = apply_command_limit(command[axis], error, axis);

      publish_cmd_vel(
        command_limited[Move::Goal::X],
        command_limited[Move::Goal::Y],
        command_limited[Move::Goal::THETA]);

      publish_state(axis, setpoint, input, command_limited[axis]);

      // Monitoring
      feedback->remained = error;
      feedback->traveled = input;
      goal_handle->publish_feedback(feedback);

      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 100,
        "Remaining distance: %f", error);
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 100,
        "Traveled distance: %f", input);

      if (std::abs(error) < goal_tolerance[axis]) {
        // If robot is inside the tolerance goal, we register the time
        if ((this->now() - inside_since) > stable_time) {
          RCLCPP_INFO(get_logger(), "Goal stable for %.2f s", stable_time.seconds());
          
          result->success = true;
          result->message = "Goal reached";

          break;  // Finish action
        }
      } else {
        // Restart time if the robot it out of the tolerance goal
        inside_since = this->now();
      }

      loop_rate.sleep();
    }

    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "Goal finished");
  }

double MotionPrimitives::pid_control(double error){

  double output = error * 1.0;

  return output;
}

double MotionPrimitives::apply_command_limit(
    double command, double error, uint8_t axis)
{
  const bool angular = axis == Move::Goal::THETA;

  const double tolerance = angular ? yaw_goal_tolerance_ : xy_goal_tolerance_;
  const double min_speed = angular ? min_angular_speed_ : min_linear_speed_;
  const double max_speed = angular ? max_angular_speed_ : max_linear_speed_;

  if (std::abs(error) < tolerance || command == 0.0)
    return 0.0;

  return std::copysign(
    std::clamp(std::abs(command), min_speed, max_speed),
    command);
}

void MotionPrimitives::publish_cmd_vel(float x, float y, float theta)
{

  if (cmd_vel_pub_ && cmd_vel_pub_->is_activated()){
    auto msg = geometry_msgs::msg::TwistStamped();
    msg.header.stamp = this->get_clock()->now();
    msg.twist.linear.x = x;
    msg.twist.linear.y = y;
    msg.twist.angular.z = theta;
    cmd_vel_pub_->publish(msg);
  }

}

void MotionPrimitives::publish_state(uint8_t type, double setpoint, double input, double output){

  if (state_pub_ && state_pub_->is_activated()){
    auto msg = motion_primitives_msgs::msg::State();
    msg.type = type;
    msg.setpoint = setpoint;
    msg.input = input;
    msg.output = output;
    state_pub_->publish(msg);
  }

}

rcl_interfaces::msg::SetParametersResult
MotionPrimitives::on_parameter_change(const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & param : parameters)
  {
    if (param.get_name() == "update_rate")
      update_rate_ = param.as_double();
    if (param.get_name() == "max_linear_speed")
      max_linear_speed_ = param.as_double();
    if (param.get_name() == "min_linear_speed")
      min_linear_speed_ = param.as_double();
    if (param.get_name() == "xy_goal_tolerance")
      xy_goal_tolerance_ = param.as_double();
    if (param.get_name() == "yaw_goal_tolerance")
      yaw_goal_tolerance_ = param.as_double();
    if (param.get_name() == "pid.kp")
      kp_ = param.as_double();
    if (param.get_name() == "pid.ki")
      ki_ = param.as_double();
    if (param.get_name() == "pid.kd")
      kd_ = param.as_double();
  }

  return result;
}

void MotionPrimitives::loop_callback()
{

}