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
      // Logic for movement goes here!
      
      feedback->current_pos = current_pos_;
      goal_handle->publish_feedback(feedback);
      loop_rate.sleep();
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