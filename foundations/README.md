# Foundations · 前期准备与 ROS 2 课程基础练习

> 本目录收录了《机器人技术与 ROS 2 应用开发》课程前期基础练习与单元实验代码（原独立练习仓库 `ROS2_Final_Assignment`），作为进入 **实验一（实车 HTTP 控制）** 与 **实验二 / 期末大作业（Gazebo 仿真、SLAM 建图与 Nav2/APF 自主导航）** 的前置技能准备。

## 学习路径与功能包一览

| 阶段 | 功能包 | 核心知识点 | 主要节点 / 文件 |
|---|---|---|---|
| 1. 节点基础 | `my_pkg` | ROS 2 C++ 节点创建、`rclcpp::init/spin` 与日志系统 | `my_node.cpp` |
| 2. 话题与 Launch | `topic_pkg` | Publisher / Subscriber 话题通信；XML / YAML / Python 三种 Launch 编排 | `publisher_node.cpp`、`subscriber_node.cpp`、`pub_sub.launch.{py,xml,yaml}` |
| 3. 底盘运动控制 | `vel_pkg` | `geometry_msgs/msg/Twist` 发布与 `/cmd_vel` 速度控制 | `vel_node.cpp` |
| 4. 激光雷达感知 | `lidar_pkg` | `sensor_msgs/msg/LaserScan` 距离解析与反应式避障逻辑 | `lidar_data.cpp`、`lidar_behavior.cpp` |
| 5. 惯性测量单元 | `imu_pkg` | `sensor_msgs/msg/Imu` 四元数转欧拉角（Yaw）与航向保持控制 | `imu_data.cpp`、`imu_behavior.cpp` |
| 6. 室内 SLAM 建图 | `slam_pkg` | RoboCup 仿真场景搭建、键盘遥控与 SLAM Toolbox 栅格建图 | `keyboard_vel_cmd.cpp`、`slam.launch.py`、`maps/my_map.{pgm,yaml}` |
| 7. Nav2 航点导航 | `nav_pkg` | Nav2 参数调优、代价地图配置与多航点顺序巡航 | `waypoint_navigation.cpp`、`nav.launch.py`、`waypoint_nav.launch.py` |

## 依赖与构建

本目录为独立的 colcon 工作空间（与 `experiments/` 下的实验工作空间隔离，互不干扰）：

```bash
cd foundations
source /opt/ros/humble/setup.bash
# 如需运行 nav_pkg 中的航点工具，请额外克隆第三方依赖 wp_map_tools：
# git clone https://github.com/6-robot/wp_map_tools.git src/wp_map_tools
colcon build --symlink-install
source install/setup.bash
```

## 快速运行示例

```bash
# 1. 运行话题发布/订阅示例（Python Launch）
ros2 launch topic_pkg pub_sub.launch.py

# 2. 运行激光雷达避障节点（需配合仿真或雷达数据源）
ros2 run lidar_pkg lidar_behavior

# 3. 运行 RoboCup 场景 SLAM 建图
ros2 launch slam_pkg slam.launch.py

# 4. 运行 Nav2 航点导航
ros2 launch nav_pkg waypoint_nav.launch.py
```

## 开源参考声明

- `slam_pkg` 与 `nav_pkg` 中的 RoboCup 室内家居仿真模型与地图场景参考开源项目 [6-robot/wpr_simulation2](https://github.com/6-robot/wpr_simulation2) 与 [6-robot/wp_map_tools](https://github.com/6-robot/wp_map_tools)（BSD/Apache 开源协议），仅用于课程学习与仿真练习。
