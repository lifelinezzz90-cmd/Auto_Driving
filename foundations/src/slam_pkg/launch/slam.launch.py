import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    slam_pkg_share = get_package_share_directory('slam_pkg')
    launch_dir = os.path.join(slam_pkg_share, 'launch')

    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'robocup_home.launch.py')
        )
    )

    slam_params = {
        "use_sim_time": True,
        "base_frame": "base_footprint",
        "odom_frame": "odom",
        "map_frame": "map",
    }
    slam_cmd = Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_node",
        output="screen",
        parameters=[slam_params],
    )

    rviz_file = os.path.join(slam_pkg_share, 'rviz', 'slam.rviz')
    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{"use_sim_time": True}],
    )

    Id = LaunchDescription()
    Id.add_action(gazebo_cmd)
    Id.add_action(slam_cmd)
    Id.add_action(rviz_cmd)
    return Id
