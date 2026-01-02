#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "robot_patrol/srv/get_direction.hpp"

using namespace std::chrono_literals;

class PatrolWithService : public rclcpp::Node {
public:
    PatrolWithService() : Node("patrol_with_service_node") {
        // 1. Publisher for movement
        publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

        // 2. Subscription for Lidar data
        subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", 10, std::bind(&PatrolWithService::scan_callback, this, std::placeholders::_1));

        // 3. Service Client
        client_ = this->create_client<robot_patrol::srv::GetDirection>("direction_service");
    }

private:
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // This is where we will call the service and send motor commands
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
    rclcpp::Client<robot_patrol::srv::GetDirection>::SharedPtr client_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PatrolWithService>());
    rclcpp::shutdown();
    return 0;
}