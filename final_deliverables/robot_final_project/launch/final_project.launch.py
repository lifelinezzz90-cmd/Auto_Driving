"""独立交付包 robot_final_project 一键启动 Launch 文件.

单条命令即可复现全部核心功能：
  ros2 launch robot_final_project final_project.launch.py mode:=nav2
  ros2 launch robot_final_project final_project.launch.py mode:=slam
  ros2 launch robot_final_project final_project.launch.py mode:=apf
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_rviz = LaunchConfiguration('launch_rviz')
    launch_ui = LaunchConfiguration('launch_ui')

    pkg_share = FindPackageShare('robot_final_project')
    gazebo_ros_share = FindPackageShare('gazebo_ros')
    nav2_bringup_share = FindPackageShare('nav2_bringup')
    slam_toolbox_share = FindPackageShare('slam_toolbox')

    world_path = PathJoinSubstitution([pkg_share, 'worlds', 'slam_room.world'])
    urdf_path = PathJoinSubstitution([pkg_share, 'urdf', 'yunyan_car.urdf.xacro'])
    map_yaml = PathJoinSubstitution([pkg_share, 'maps', 'slam_room_map.yaml'])
    nav2_params = PathJoinSubstitution([pkg_share, 'config', 'nav2_params.yaml'])
    slam_params = PathJoinSubstitution([pkg_share, 'config', 'mapper_params_online_async.yaml'])
    apf_params = PathJoinSubstitution([pkg_share, 'config', 'apf_params.yaml'])
    ui_params = PathJoinSubstitution([pkg_share, 'config', 'dashboard_params.yaml'])
    nav2_rviz = PathJoinSubstitution([pkg_share, 'rviz', 'nav2_view.rviz'])
    sim_rviz = PathJoinSubstitution([pkg_share, 'rviz', 'sim_view.rviz'])

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_path]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo_ros_share, 'launch', 'gazebo.launch.py'])
        ),
        launch_arguments={'world': world_path}.items(),
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'robot_description': robot_description}],
    )

    spawn_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        arguments=['-topic', 'robot_description', '-entity', 'yunyan_car', '-x', '0.0', '-y', '0.0', '-z', '0.05'],
        output='screen',
    )

    # 模式 1: Nav2 静态地图定位 + 导航
    nav2_static = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([nav2_bringup_share, 'launch', 'localization_launch.py'])
                ),
                condition=IfCondition(PythonExpression(["'", mode, "' == 'nav2'"])),
                launch_arguments={
                    'map': map_yaml,
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params,
                    'autostart': 'true',
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([nav2_bringup_share, 'launch', 'navigation_launch.py'])
                ),
                condition=IfCondition(PythonExpression(["'", mode, "' in ('nav2', 'slam')"])),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params,
                    'autostart': 'true',
                }.items(),
            ),
        ],
    )

    # 模式 2: SLAM Toolbox 实时建图
    slam_online = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([slam_toolbox_share, 'launch', 'online_async_launch.py'])
                ),
                condition=IfCondition(PythonExpression(["'", mode, "' == 'slam'"])),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'slam_params_file': slam_params,
                }.items(),
            )
        ],
    )

    # 模式 3: APF 人工势场无地图避障
    apf_node = TimerAction(
        period=6.0,
        actions=[
            Node(
                condition=IfCondition(PythonExpression(["'", mode, "' == 'apf'"])),
                package='robot_final_project',
                executable='apf_avoidance',
                name='apf_avoidance',
                parameters=[apf_params, {'use_sim_time': use_sim_time}],
                output='screen',
            )
        ],
    )

    # Web 监控与导航控制台 (:8088)
    ui_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                condition=IfCondition(launch_ui),
                package='robot_final_project',
                executable='web_dashboard',
                name='web_dashboard',
                parameters=[ui_params, {'use_sim_time': use_sim_time}],
                output='screen',
            )
        ],
    )

    # RViz2（按模式加载对应视图配置）
    rviz_nav_node = TimerAction(
        period=7.0,
        actions=[
            Node(
                condition=IfCondition(PythonExpression([
                    "'", launch_rviz, "' == 'true' and '", mode, "' in ('nav2', 'slam')"
                ])),
                package='rviz2',
                executable='rviz2',
                name='rviz2_nav',
                arguments=['-d', nav2_rviz],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            ),
            Node(
                condition=IfCondition(PythonExpression([
                    "'", launch_rviz, "' == 'true' and '", mode, "' == 'apf'"
                ])),
                package='rviz2',
                executable='rviz2',
                name='rviz2_sim',
                arguments=['-d', sim_rviz],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='nav2', description='nav2 | slam | apf'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo sim clock'),
        DeclareLaunchArgument('launch_rviz', default_value='true', description='Launch RViz2'),
        DeclareLaunchArgument('launch_ui', default_value='true', description='Launch Web Dashboard (:8088)'),
        LogInfo(msg=['[robot_final_project] 一键启动模式: ', mode]),
        gazebo,
        rsp_node,
        spawn_node,
        nav2_static,
        slam_online,
        apf_node,
        ui_node,
        rviz_nav_node,
    ])
