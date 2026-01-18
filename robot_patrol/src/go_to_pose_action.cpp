#include <functional>
#include <memory>
#include <thread>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "robot_patrol/action/go_to_pose.hpp" // Your custom interface
#include <tf2/utils.h>

class GoToPose : public rclcpp::Node
{
public:
  using GoToPoseAction = robot_patrol::action::GoToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<GoToPoseAction>;

  explicit GoToPose(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("go_to_pose_action_server", options)
  {
    // 1. Action Server setup
    this->action_server_ = rclcpp_action::create_server<GoToPoseAction>(
      this, "go_to_pose",
      std::bind(&GoToPose::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&GoToPose::handle_cancel, this, std::placeholders::_1),
      std::bind(&GoToPose::handle_accepted, this, std::placeholders::_1));

    // 2. Pub/Sub setup
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, std::bind(&GoToPose::odom_callback, this, std::placeholders::_1));
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  }

private:
  // --- Callbacks ---
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_pos_.x = msg->pose.pose.position.x;
    current_pos_.y = msg->pose.pose.position.y;
    // Convert Quaternion to Yaw (radians)
    current_pos_.theta = tf2::getYaw(msg->pose.pose.orientation);
  }

  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &, std::shared_ptr<const GoToPoseAction::Goal> goal) {
    RCLCPP_INFO(this->get_logger(), "Received goal: x=%f, y=%f", goal->goal_pos.x, goal->goal_pos.y);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>) {
    RCLCPP_INFO(this->get_logger(), "Goal canceled");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle) {
    // Execute in a new thread to avoid blocking the executor
    std::thread{std::bind(&GoToPose::execute, this, std::placeholders::_1), goal_handle}.detach();
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle) {
    auto feedback = std::make_shared<GoToPoseAction::Feedback>();
    auto result = std::make_shared<GoToPoseAction::Result>();
    const auto goal = goal_handle->get_goal();

    // --- Control Loop ---
    rclcpp::Rate loop_rate(10); // 10Hz
    while (rclcpp::ok()) {
      // 1. Calculate distance to goal
    double diff_x = goal->goal_pos.x - current_pos_.x;
    double diff_y = goal->goal_pos.y - current_pos_.y;
    double distance = std::sqrt(diff_x * diff_x + diff_y * diff_y);

    // 2. Check if we reached the goal (threshold of 0.1 meters)
    if (distance < 0.1) {
        break; 
    }

    // 3. Calculate target heading
    double target_yaw = std::atan2(diff_y, diff_x);
    double angle_error = target_yaw - current_pos_.theta;

    // 4. Normalize the angle error to [-pi, pi]
    while (angle_error > M_PI)  angle_error -= 2.0 * M_PI;
    while (angle_error < -M_PI) angle_error += 2.0 * M_PI;

    // 5. Create the velocity message
    auto vel_msg = geometry_msgs::msg::Twist();
    vel_msg.linear.x = 0.2;              // Fixed linear speed
    vel_msg.angular.z = 0.5 * angle_error; // Turn towards the goal

    cmd_pub_->publish(vel_msg);

    // 6. Send feedback every second
    feedback->current_pos = current_pos_;
    goal_handle->publish_feedback(feedback);

    loop_rate.sleep();
  }

  // Stop the robot and send result
  cmd_pub_->publish(geometry_msgs::msg::Twist());
  result->status = true;
  goal_handle->succeed(result);
}
  }

  // --- Variables ---
  rclcpp_action::Server<GoToPoseAction>::SharedPtr action_server_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  geometry_msgs::msg::Pose2D current_pos_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoToPose>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}