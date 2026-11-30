"""课程期末大作业一键启动入口 (单命令复现 Gazebo + 导航/建图/避障 + Web 控制台).

用法示例:
  # 1. Nav2 静态地图自主导航（默认）
  ros2 launch yunyan_nav final_project.launch.py mode:=nav2

  # 2. SLAM Toolbox 实时建图 + Nav2 联调
  ros2 launch yunyan_nav final_project.launch.py mode:=slam

  # 3. APF 人工势场无地图避障
  ros2 launch yunyan_nav final_project.launch.py mode:=apf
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
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """生成一体化仿真与自主导航 Launch 描述."""
    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_rviz = LaunchConfiguration('launch_rviz')
    launch_ui = LaunchConfiguration('launch_ui')

    yunyan_sim_share = FindPackageShare('yunyan_sim')
    yunyan_nav_share = FindPackageShare('yunyan_nav')

    apf_params = PathJoinSubstitution(
        [yunyan_nav_share, 'config', 'apf_params.yaml']
    )
    dashboard_params = PathJoinSubstitution(
        [yunyan_nav_share, 'config', 'dashboard_params.yaml']
    )

    declare_mode = DeclareLaunchArgument(
        'mode',
        default_value='nav2',
        description='运行模式: nav2 (静态地图导航) | slam (实时SLAM+Nav2) | apf (人工势场避障)',
    )
    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='统一使用 Gazebo 仿真时钟'
    )
    declare_rviz = DeclareLaunchArgument(
        'launch_rviz', default_value='true', description='是否启动 RViz2'
    )
    declare_ui = DeclareLaunchArgument(
        'launch_ui', default_value='true', description='是否启动 Web 监控控制台 (:8088)'
    )

    # 1. 启动 Gazebo 仿真世界与机器人（在 nav2/slam 模式下由 nav2_sim 启动专属 RViz）
    sim_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([yunyan_sim_share, 'launch', 'sim_bringup.launch.py'])
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'launch_rviz': PythonExpression([
                "'true' if ('", mode, "' == 'apf' and '", launch_rviz, "' == 'true') else 'false'"
            ]),
        }.items(),
    )

    # 2. 延时 6 秒等待 Gazebo 物理引擎与 /clock 稳定后启动对应导航模块
    nav2_static_launch = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([yunyan_nav_share, 'launch', 'nav2_sim.launch.py'])
                ),
                condition=IfCondition(
                    PythonExpression(["'", mode, "' == 'nav2'"])
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'slam': 'False',
                    'launch_rviz': launch_rviz,
                }.items(),
            )
        ],
    )

    nav2_slam_launch = TimerAction(
        period=6.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([yunyan_nav_share, 'launch', 'nav2_sim.launch.py'])
                ),
                condition=IfCondition(
                    PythonExpression(["'", mode, "' == 'slam'"])
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'slam': 'True',
                    'launch_rviz': launch_rviz,
                }.items(),
            )
        ],
    )

    apf_node = TimerAction(
        period=6.0,
        actions=[
            Node(
                condition=IfCondition(
                    PythonExpression(["'", mode, "' == 'apf'"])
                ),
                package='yunyan_nav',
                executable='apf_avoidance',
                name='apf_avoidance',
                parameters=[apf_params, {'use_sim_time': use_sim_time}],
                output='screen',
            )
        ],
    )

    # 3. 启动实时 Web 控制台 UI (http://localhost:8088)
    web_ui_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                condition=IfCondition(launch_ui),
                package='yunyan_nav',
                executable='web_dashboard',
                name='web_dashboard',
                parameters=[dashboard_params, {'use_sim_time': use_sim_time}],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        declare_mode,
        declare_sim_time,
        declare_rviz,
        declare_ui,
        LogInfo(msg=['[final_project] 启动一体化仿真系统，模式: ', mode]),
        sim_bringup,
        nav2_static_launch,
        nav2_slam_launch,
        apf_node,
        web_ui_node,
    ])
