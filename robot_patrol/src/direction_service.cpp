#include "rclcpp/rclcpp.hpp"
#include "robot_patrol/srv/get_direction.hpp" 
#include "sensor_msgs/msg/laser_scan.hpp"
#include <string>

using GetDirection = robot_patrol::srv::GetDirection;

class DirectionService : public rclcpp::Node {
public:
    DirectionService() : Node("direction_service_node") {
        service_ = this->create_service<GetDirection>(
            "/direction_service",
            std::bind(&DirectionService::handle_service, this, std::placeholders::_1, std::placeholders::_2));
        RCLCPP_INFO(this->get_logger(), "Direction Service Server is ready.");
    }

private:
    void handle_service(const std::shared_ptr<GetDirection::Request> request,
                        std::shared_ptr<GetDirection::Response> response) {
        
        auto ranges = request->laser_data.ranges;
        int total_rays = ranges.size();
        
        // Define the three 60° sections (Assuming 180° front-facing scan)
        // Adjust these indexes based on your specific robot's LIDAR range
        int section_size = total_rays / 3; 

        float total_dist_right = 0.0;
        float total_dist_front = 0.0;
        float total_dist_left = 0.0;

         // Decision logic based on highest total distance
        float min_dist_front = 10.0; // Start with a large value

        // Sum distances for each 60° section
        for (int i = 30; i < 90; i++) total_dist_right += ranges[i];
        for (int i = 111; i < 171; i++) total_dist_left += ranges[i];

        // Focused front window for the stop trigger
        for (int i = 90; i < 110; i++) {
            if (ranges[i] < min_dist_front) {
                min_dist_front = ranges[i];
            }   
        }
        RCLCPP_INFO(this->get_logger(), "Min Front: %f | Right Sum: %f | Left Sum: %f", 
             min_dist_front, total_dist_right, total_dist_left);
             
        // Decision logic
        float threshold = 0.6; 
        RCLCPP_INFO(this->get_logger(), "Min Front Dist: %f", min_dist_front);
        if (min_dist_front > threshold) {
            response->direction = "forward";
        } else if (total_dist_left > total_dist_right) {
            response->direction = "left";
        } else {
            response->direction = "right";
    }

        RCLCPP_INFO(this->get_logger(), "Service call: Selected %s", response->direction.c_str());
    }

    rclcpp::Service<GetDirection>::SharedPtr service_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DirectionService>());
    rclcpp::shutdown();
    return 0;
}