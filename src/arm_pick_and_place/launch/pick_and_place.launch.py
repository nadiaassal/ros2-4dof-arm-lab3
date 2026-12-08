from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    server_node = Node(
        package='arm_pick_and_place',
        executable='pick_and_place_server.py',
        output='screen',
    )
    return LaunchDescription([server_node])
