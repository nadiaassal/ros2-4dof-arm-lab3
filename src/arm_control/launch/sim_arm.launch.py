import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('arm_description')
    ctrl_share = get_package_share_directory('arm_control')

    xacro_file = os.path.join(desc_share, 'urdf', 'arm.urdf.xacro')
    world_file = os.path.join(desc_share, 'worlds', 'lab2_world.sdf')
    ctrl_yaml = os.path.join(ctrl_share, 'config', 'arm_controllers.yaml')

    robot_description = Command(['xacro ', xacro_file])

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen',
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'lab2_arm'],
        output='screen',
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    arm_ctrl_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager', '--param-file', ctrl_yaml],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
    )

    delayed_spawners = TimerAction(
        period=4.0,
        actions=[jsb_spawner, arm_ctrl_spawner],
    )

    return LaunchDescription([
        gz_sim,
        rsp_node,
        spawn_entity,
        bridge_node,
        delayed_spawners,
        rviz_node,
    ])
