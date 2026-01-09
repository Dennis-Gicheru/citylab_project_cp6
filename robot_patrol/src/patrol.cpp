#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "robot_patrol/srv/get_direction.hpp"
#include <chrono>

using namespace std::chrono_literals;

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol_node") {
    // Subscriber with SensorDataQoS for simulation compatibility
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(),
        std::bind(&Patrol::scan_callback, this, std::placeholders::_1));

    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

    // Service Client
    client_ = this->create_client<robot_patrol::srv::GetDirection>("direction_service");

    RCLCPP_INFO(this->get_logger(), "Patrol Node started. Looking for 'direction_service'...");
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    if (!client_->wait_for_service(100ms)) {
      return; // Quietly return if service isn't ready yet
    }

    auto request = std::make_shared<robot_patrol::srv::GetDirection::Request>();
    request->laser_data = *msg;

    // Correct way to bind the callback with the SharedFuture
    auto callback = std::bind(&Patrol::service_response_callback, this, std::placeholders::_1);
    client_->async_send_request(request, callback);
  }

  // CORRECTED: The signature must use rclcpp::Client<...>::SharedFuture
  void service_response_callback(rclcpp::Client<robot_patrol::srv::GetDirection>::SharedFuture future) {
    auto response = future.get();
    auto drive_msg = geometry_msgs::msg::Twist();

    if (response->direction == "forward") {
      // CLEAR: Move forward safely
      drive_msg.linear.x = 0.1;
      drive_msg.angular.z = 0.0;
    } else if (response->direction == "left") {
      // OBSTACLE: Stop forward motion and spin left
      drive_msg.linear.x = 0.0;     // <--- STOP---->
      drive_msg.angular.z = 1.0;
    } else if (response->direction == "right") {
      // OBSTACLE: Stop forward motion and spin right
      drive_msg.linear.x = 0.0;     // <--- STOP
      drive_msg.angular.z = -1.0;
    }

    vel_pub_->publish(drive_msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::Client<robot_patrol::srv::GetDirection>::SharedPtr client_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}