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
    
    return LaunchDescription([

        # 1. Start the Action Server node
        Node(
            package='robot_patrol',
            executable='go_to_pose_action_node',
            name='go_to_pose_action_server',
            output='screen',
            remappings=[
                ('/odom', '/fastbot_1/odom'),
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