import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # 1. Define the path to your saved rviz config
    rviz_config_path = os.path.join(
        get_package_share_directory('robot_patrol'),
        'rviz',
        'patrol_config.rviz'
    )
    print(f"DEBUG: Looking for RViz config at: {rviz_config_path}")
    return LaunchDescription([

        # 1. Start the Direction Service Server
        Node(
            package='robot_patrol',
            executable='direction_service_node',
            output='screen',
            remappings=[
                ('/scan', '/fastbot_1/scan')]
        ),
        # 2. Start the Patrol Node (The Client)
        Node(
            package='robot_patrol',
            executable='patrol_with_service_node',
            output='screen',
            remappings=[
                ('/scan', '/fastbot_1/scan'),
                ('/cmd_vel', '/fastbot_1/cmd_vel')]
        ),
        # 3. Start RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_path]
            )
    ])