from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{'device_id': 0, 'deadzone': 0.05}],
        ),
        Node(
            package='controller',
            executable='joy_controller',
            name='joy_controller',
            output='screen',
        ),
    ])