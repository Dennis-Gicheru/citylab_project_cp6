from launch import LaunchDescription
from launch_ros.actions import Node

#To verify the file is loading
print("\n" + "="*40)
print("CHECK: The latest version of start_test_service.launch.py is loading!")
print("="*40 + "\n")

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_patrol',
            executable='test_service_node',
            name='test_service_node',
            output='screen',
            remappings=[
                ('/scan', '/fastbot_1/scan')
            ]
        )
    ])