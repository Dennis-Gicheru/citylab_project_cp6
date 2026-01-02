#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol_node") {
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&Patrol::scan_callback, this, std::placeholders::_1));

    vel_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                     std::bind(&Patrol::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Patrol Node has been started.");
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    last_scan_time_ = this->now();

    float max_dist = 0.0;
    float target_angle = 0.0;
    int total_rays = msg->ranges.size();

    // Define the front-facing arc (from -90 to +90 degrees)
    int start_idx = total_rays / 4;
    int end_idx = 3 * total_rays / 4;

    obstacle_detected_ = false;

    for (int i = start_idx; i < end_idx; i++) {
      float range = msg->ranges[i];
      int center_idx = total_rays / 2;

      // 1. Better Obstacle Detection
      if (i > center_idx - 30 && i < center_idx + 30) {
        if (range < 0.7 && range > 0.4) { // Floor is < 0.4m
          obstacle_detected_ = true;
        }
      }

      // 2. Find the Furthest Point (Target)

      if (!std::isinf(range) && !std::isnan(range) && range > 0.4) {
        if (range > max_dist) {
          max_dist = range;
          // Correct Math: Result will be negative for Right, positive for Left
          target_angle = msg->angle_min + (i * msg->angle_increment);
        }
      }
    }
    direction_ = target_angle;
  }

  void control_loop() {
    auto msg = geometry_msgs::msg::Twist();

    // Watchdog
    if ((this->now() - last_scan_time_).seconds() > 0.6) {
      vel_pub_->publish(msg);
      return;
    }

    if (obstacle_detected_) {
      // OBSTACLE: Stop moving forward and turn toward the opening
      msg.linear.x = 0.0;
      // If direction_ is -0.5, it turns Right. If +0.5, it turns Left.
      msg.angular.z = std::clamp(direction_, -0.6f, 0.6f);
    } else {
      // CLEAR: Move forward
      msg.linear.x = 0.1;
      msg.angular.z = 0.0;
    }

    vel_pub_->publish(msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  float direction_ = 0.0;
  bool obstacle_detected_ = false; // Flag to track 35cm threshold
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}