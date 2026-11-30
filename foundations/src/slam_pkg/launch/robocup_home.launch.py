import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    slam_pkg_share = get_package_share_directory('slam_pkg')
    launch_file_dir = os.path.join(slam_pkg_share, 'launch')

    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    pose_x = LaunchConfiguration('pose_x', default='-6.0')
    pose_y = LaunchConfiguration('pose_y', default='-0.5')
    pose_theta = LaunchConfiguration('pose_theta', default='0.0')
    paused = LaunchConfiguration('paused', default='false')

    world = os.path.join(slam_pkg_share, 'worlds', 'robocup_home.world')

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={
            'world': world,
            'pause': paused,
        }.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )

    spawn_robot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_wpb_lidar.launch.py')
        ),
        launch_arguments={
            'pose_x': pose_x,
            'pose_y': pose_y,
            'pose_theta': pose_theta,
            'use_sim_time': use_sim_time,
        }.items()
    )

    spawn_objects = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'spawn_objects.launch.py')
        )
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
    ld.add_action(DeclareLaunchArgument(
        'paused', default_value='false', description='启动后暂停物理，等待按 Play'))

    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(spawn_robot_cmd)
    ld.add_action(spawn_objects)

    return ld
