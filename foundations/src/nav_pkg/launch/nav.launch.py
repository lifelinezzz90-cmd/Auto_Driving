#!/usr/bin/env python3
"""Nav2 导航总入口：仿真场景 + Nav2 导航栈 + RViz，一个文件全部拉起。

全部场景资源自包含在 nav_pkg 内：
  worlds / urdf / models / meshes  ← 场景（拷自 slam_pkg 的修正版）
  config/nav2_params.yaml          ← Nav2 参数
  rviz/navi.rviz                   ← RViz 配置
地图不拷贝，直接引用 slam_pkg/maps/my_map.yaml（建图产物的唯一来源，
重新建图后导航自动用新图，无需同步）。
只有 Gazebo 引擎和 Nav2 栈来自系统包。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg_share = get_package_share_directory('nav_pkg')
    slam_pkg_share = get_package_share_directory('slam_pkg')
    launch_dir = os.path.join(nav_pkg_share, 'launch')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    # ── 可传参数 ──
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    pose_x = LaunchConfiguration('pose_x', default='-6.0')
    pose_y = LaunchConfiguration('pose_y', default='-0.5')
    pose_theta = LaunchConfiguration('pose_theta', default='0.0')

    # ── 资源路径 ──
    # 地图引用 slam_pkg（建图产物唯一来源），其余全部本包
    map_file = os.path.join(slam_pkg_share, 'maps', 'my_map.yaml')
    nav_param_file = os.path.join(nav_pkg_share, 'config', 'nav2_params.yaml')
    rviz_file = os.path.join(nav_pkg_share, 'rviz', 'navi.rviz')

    # ══ 1. 仿真场景：Gazebo + 机器人 + 家具（本包 robocup_home.launch.py）══
    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'robocup_home.launch.py')
        ),
        launch_arguments={
            'pose_x': pose_x,
            'pose_y': pose_y,
            'pose_theta': pose_theta,
            'use_sim_time': use_sim_time,
        }.items()
    )

    # ══ 2. Nav2 导航栈（map_server + amcl + planner + controller …）══
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_launch_dir, 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'True',
            'params_file': nav_param_file,
        }.items(),
    )

    # ══ 3. RViz ══
    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
    )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='使用 Gazebo 仿真时钟'))
    ld.add_action(DeclareLaunchArgument(
        'pose_x', default_value='-6.0', description='机器人初始 X 坐标(米)'))
    ld.add_action(DeclareLaunchArgument(
        'pose_y', default_value='-0.5', description='机器人初始 Y 坐标(米)'))
    ld.add_action(DeclareLaunchArgument(
        'pose_theta', default_value='0.0', description='机器人初始朝向(弧度)'))

    ld.add_action(gazebo_cmd)
    ld.add_action(navigation_cmd)
    ld.add_action(rviz_cmd)
    return ld
