from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Start the Direction Service Server
        Node(
            package='robot_patrol',
            executable='direction_service_node',
            output='screen'
        ),
        # 2. Start the Patrol Node (The Client)
        Node(
            package='robot_patrol',
            executable='patrol_with_service_node',
            output='screen'
        )
    ])