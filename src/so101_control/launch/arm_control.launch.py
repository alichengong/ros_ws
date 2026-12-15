from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='so101_control',
            executable='arm_mover',
            name='arm_mover',
            output='screen'
        ),
    ])