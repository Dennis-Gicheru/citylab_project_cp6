#include <functional>
#include <memory>
#include <thread>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "robot_patrol/action/go_to_pose.hpp"

class GoToPose : public rclcpp::Node
{
public:
  // Shortcut aliases to make the code more readable
  using GoToPoseAction = robot_patrol::action::GoToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<GoToPoseAction>;

  explicit GoToPose(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("go_to_pose_action_server", options)
  {
    // Initialize current position variables
    current_pos_.x = 0.0;
    current_pos_.y = 0.0;
    current_pos_.theta = 0.0;

    // 1. Create the Action Server
    // This sets up the name "go_to_pose" and connects the three required callbacks
    this->action_server_ = rclcpp_action::create_server<GoToPoseAction>(
      this, "go_to_pose",
      std::bind(&GoToPose::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&GoToPose::handle_cancel, this, std::placeholders::_1),
      std::bind(&GoToPose::handle_accepted, this, std::placeholders::_1));

    // 2. Subscribe to Odometry to know where the robot is
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, std::bind(&GoToPose::odom_callback, this, std::placeholders::_1));
    
    // 3. Publisher to move the robot
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    
    RCLCPP_INFO(this->get_logger(), "GoToPose Action Server is ready!");
  }

private:
  // --- Member Variables ---
  rclcpp_action::Server<GoToPoseAction>::SharedPtr action_server_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  geometry_msgs::msg::Pose2D current_pos_;

  // Callback: Updates the robot's internal position whenever /odom receives a message
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_pos_.x = msg->pose.pose.position.x;
    current_pos_.y = msg->pose.pose.position.y;
    
    // Manual Quaternion to Yaw conversion
    double x = msg->pose.pose.orientation.x;
    double y = msg->pose.pose.orientation.y;
    double z = msg->pose.pose.orientation.z;
    double w = msg->pose.pose.orientation.w;

    // This formula extracts the rotation around the Z-axis (Yaw)
    double siny_cosp = 2 * (w * z + x * y);
    double cosy_cosp = 1 - 2 * (y * y + z * z);
    current_pos_.theta = std::atan2(siny_cosp, cosy_cosp);
  }

  // Callback: Decides whether to accept or reject a new goal request
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &, std::shared_ptr<const GoToPoseAction::Goal> goal) {
    RCLCPP_INFO(this->get_logger(), "Received goal: x=%f, y=%f", goal->goal_pos.x, goal->goal_pos.y);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // Callback: Handles requests to stop the action mid-way
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>) {
    RCLCPP_INFO(this->get_logger(), "Goal canceled");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // Callback: Once goal is accepted, start the execution thread
  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle) {
    // We run the execution in a separate thread so we don't block the node
    std::thread{std::bind(&GoToPose::execute, this, std::placeholders::_1), goal_handle}.detach();
  }

  // Main Logic Loop: Where the robot actually moves
  void execute(const std::shared_ptr<GoalHandle> goal_handle) {
    auto feedback = std::make_shared<GoToPoseAction::Feedback>();
    auto result = std::make_shared<GoToPoseAction::Result>();
    const auto goal = goal_handle->get_goal();

    rclcpp::Rate loop_rate(10); // Run at 10Hz (10 times per second)

    while (rclcpp::ok()) {
      // 1. Calculate the distance error (hypotenuse)
      double diff_x = goal->goal_pos.x - current_pos_.x;
      double diff_y = goal->goal_pos.y - current_pos_.y;
      double distance = std::sqrt(diff_x * diff_x + diff_y * diff_y);

      // 2. Check if the robot is "close enough" (10cm tolerance)
      if (distance < 0.1) {
        break; // Exit the loop to finish the action
      }

      // 3. Calculate the angle to the goal
      double target_yaw = std::atan2(diff_y, diff_x);
      double angle_error = target_yaw - current_pos_.theta;

      // 4. Normalize Angle: Ensure the robot turns the shortest way
      // (Example: turns -10 degrees instead of +350 degrees)
      while (angle_error > M_PI)  angle_error -= 2.0 * M_PI;
      while (angle_error < -M_PI) angle_error += 2.0 * M_PI;

      // 5. Send Velocity Command
      auto vel_msg = geometry_msgs::msg::Twist();
      vel_msg.linear.x = 0.2;               // Fixed forward speed
      vel_msg.angular.z = 0.5 * angle_error; // Steering proportional to error
      cmd_pub_->publish(vel_msg);

      // 6. Provide Feedback to the client
      feedback->current_pos = current_pos_;
      goal_handle->publish_feedback(feedback);

      loop_rate.sleep();
    }

    // Goal Reached: Stop the robot and send the success status
    cmd_pub_->publish(geometry_msgs::msg::Twist()); // Publish zero velocity
    result->status = true;
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "Goal reached successfully!");
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoToPose>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}