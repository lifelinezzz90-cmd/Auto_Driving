#!/usr/bin/env python3
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    slam_pkg_share = get_package_share_directory('slam_pkg')

    urdf_path = os.path.join(slam_pkg_share, 'urdf', 'wpb_home_lidar.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as infp:
        robot_desc = infp.read()
        doc = xacro.parse(robot_desc)
        xacro.process_doc(doc)
        robot_description = doc.toxml()

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    pose_x = LaunchConfiguration('pose_x', default='0.0')
    pose_y = LaunchConfiguration('pose_y', default='0.0')
    pose_theta = LaunchConfiguration('pose_theta', default='0.0')

    robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    start_gazebo_ros_spawner_cmd = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-package_to_model',
            '-topic', 'robot_description',
            '-entity', 'wpb_home',
            '-x', pose_x,
            '-y', pose_y,
            '-Y', pose_theta,
        ],
        output='screen',
    )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='使用 Gazebo 仿真时钟'))
    ld.add_action(DeclareLaunchArgument(
        'pose_x', default_value='0.0', description='机器人初始 X 坐标(米)'))
    ld.add_action(DeclareLaunchArgument(
        'pose_y', default_value='0.0', description='机器人初始 Y 坐标(米)'))
    ld.add_action(DeclareLaunchArgument(
        'pose_theta', default_value='0.0', description='机器人初始朝向(弧度)'))

    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(start_gazebo_ros_spawner_cmd)

    return ld
