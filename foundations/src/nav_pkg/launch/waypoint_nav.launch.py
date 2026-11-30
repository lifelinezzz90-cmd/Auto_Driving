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
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    pose_x = LaunchConfiguration('pose_x', default='-6.0')
    pose_y = LaunchConfiguration('pose_y', default='-0.5')
    pose_theta = LaunchConfiguration('pose_theta', default='0.0')

    map_file = os.path.join(slam_pkg_share, 'maps', 'my_map.yaml')   # 建图成果
    nav_param_file = os.path.join(nav_pkg_share, 'config', 'nav2_params.yaml')
    rviz_file = os.path.join(nav_pkg_share, 'rviz', 'navi.rviz')

    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_pkg_share, 'launch', 'robocup_home.launch.py')
        ),
        launch_arguments={
            'pose_x': pose_x,
            'pose_y': pose_y,
            'pose_theta': pose_theta,
            'use_sim_time': use_sim_time,
        }.items()
    )

    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_launch_dir, 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'True',
            'params_file': nav_param_file,
        }.items()
    )

    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    wp_edit_cmd = Node(
        package='wp_map_tools',
        executable='wp_edit_node',
        name='wp_edit_node',
        output='screen',
    )

    wp_navi_server_cmd = Node(
        package='wp_map_tools',
        executable='wp_navi_server',
        name='wp_navi_server',
        output='screen',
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
    ld.add_action(wp_edit_cmd)
    ld.add_action(wp_navi_server_cmd)
    return ld
