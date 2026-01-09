#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "robot_patrol/srv/get_direction.hpp"
#include <chrono>

using namespace std::chrono_literals;

class TestService : public rclcpp::Node {
public:
    TestService() : Node("test_service_node") {
        client_ = this->create_client<robot_patrol::srv::GetDirection>("direction_service");
        
        // Subscription using SensorDataQoS for simulation compatibility
        subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(), 
            std::bind(&TestService::scan_callback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->get_logger(), "Test Service Node started. Waiting for LIDAR...");
    }

private:
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        if (!client_->wait_for_service(1s)) {
            RCLCPP_WARN(this->get_logger(), "Service 'direction_service' not available...");
            return;
        }

        auto request = std::make_shared<robot_patrol::srv::GetDirection::Request>();
        request->laser_data = *msg;

        // Using async_send_request but handling the result via a future callback 
        // to avoid calling spin_until_future_complete inside a spinning node.
        client_->async_send_request(request, 
            [this](rclcpp::Client<robot_patrol::srv::GetDirection>::SharedFuture future) {
                auto response = future.get();
                RCLCPP_INFO(this->get_logger(), "Service Response: [%s]", response->direction.c_str());
            });
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
    rclcpp::Client<robot_patrol::srv::GetDirection>::SharedPtr client_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TestService>());
    rclcpp::shutdown();
    return 0;
}