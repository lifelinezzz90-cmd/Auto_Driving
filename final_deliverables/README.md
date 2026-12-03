# 《机器人技术与 ROS 2 应用开发》期末大作业交付物

> **自拟题目**：基于 ROS 2 与 Nav2/APF 双方案的移动机器人仿真建图、自主导航与避障系统设计（对应备选题目第 02 题拓展）  
> **开发环境**：Ubuntu 22.04 LTS · ROS 2 Humble · Gazebo Classic 11 · RViz2 · Web Mission Control UI

---

## 一、交付物清单对照表（对应课程要求表 3）

| 序号 | 交付物 | 文件 / 目录 | 说明 |
|---|---|---|---|
| 1 | 功能包源码 | [`robot_final_project/`](./robot_final_project/) | 标准 ROS 2 `ament_python` 独立功能包，含 `launch/`、`config/`、`urdf/`、`worlds/`、`maps/`、`rviz/` 及源码 |
| 2 | 运行说明 | [`README.md`](./README.md) | 本文件：依赖安装、编译步骤、单命令复现、话题/TF 说明、已知问题与开源声明 |
| 3 | 课程设计报告 | [`report.pdf`](./report.pdf) / [`report.docx`](./report.docx) / [`report.md`](./report.md) | 严格按附录 A 撰写（6 章 + 11 篇参考文献 + 11 张带数据来源与采集条件标注的实测图表，含页眉页码） |
| 4 | 演示视频 | [`demo.mp4`](./demo.mp4) | 3 分 58 秒（238 s），1280×720 H.264（5.75 MB），完整展示环境、TF、SLAM、Nav2 5 航点、APF 避障与 Web UI |
| 5 | 地图与数据 | [`maps/`](./maps/)、[`data/`](./data/) | `slam_room_map.{pgm,yaml}`、`slam_live_verified.{pgm,yaml}`、`nav2_trials.csv`、`nav2_trajectory.csv`、`apf_telemetry.csv`、`env_verification.txt` |
| 6 | 选题与分工表 | [`selection.docx`](./selection.docx) | 第十一组（郝译朗、周宏博）双人交叉协同分工、阶段里程碑与教师审核确认表 |
| 7 | 课程汇报 PPT | [`presentation.pptx`](./presentation.pptx) / [`presentation.pdf`](./presentation.pdf) | 18 页 16:9 宽屏课程综合汇报，含团队分工、前期准备、实验一至三、GitHub/教材/B站学习资源与排障总结 |

---

## 二、依赖安装

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-tf2-tools \
  ros-humble-xacro \
  python3-colcon-common-extensions
```

---

## 三、干净环境编译与单命令复现

```bash
# 1. 创建干净工作空间并放入 robot_final_project
mkdir -p ~/final_ws/src
cp -r robot_final_project ~/final_ws/src/
cd ~/final_ws

# 2. 编译并加载环境
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select robot_final_project
source install/setup.bash

# 3. 单条命令一键启动（任选一种模式）
# 模式 1（默认）：Nav2 已知静态地图自主导航 + RViz2 + Web 控制台
ros2 launch robot_final_project final_project.launch.py mode:=nav2

# 模式 2：SLAM Toolbox 实时在线建图 + Nav2 导航联调
ros2 launch robot_final_project final_project.launch.py mode:=slam

# 模式 3：APF 人工势场无地图反应式避障
ros2 launch robot_final_project final_project.launch.py mode:=apf
```

启动后在浏览器访问 **http://localhost:8088** 即可打开实时 Web 监控与导航控制台（查看激光点云、实时轨迹、障碍物净空，一键下发 Nav2 目标航点或触发 E-STOP 急停）。

---

## 四、话题与 TF 坐标系说明

- **完整 TF 树**：`map` → `odom`（AMCL 或 SLAM Toolbox 发布，两者互斥）→ `base_footprint`（Gazebo 差速插件发布）→ `base_link` → `laser_link`（`robot_state_publisher` 静态发布）。
- **核心话题**：
  - `/rpl_scan`（`sensor_msgs/LaserScan`）：360° 10Hz 激光雷达数据，量程 0.15–12.0 m
  - `/odom`（`nav_msgs/Odometry`）：差速底盘里程计与实时速度
  - `/cmd_vel`（`geometry_msgs/Twist`）：底盘速度控制指令
  - `/map`（`nav_msgs/OccupancyGrid`）：0.05 m 分辨率占用栅格地图
  - `/plan`（`nav_msgs/Path`）：Nav2 NavFn 全局规划路径
  - `navigate_to_pose`（`nav2_msgs/action/NavigateToPose`）：Nav2 目标导航动作接口

---

## 五、实测定量指标摘要

- **方案 A（Nav2 静态地图 5 航点定量测试，`data/nav2_trials.csv`）**：5/5 全部成功（100%），平均位置到达误差 **0.242 m**（范围 0.137–0.390 m），总行驶里程 **12.84 m**，全程最小障碍净空 **0.27 m**（零碰撞）。
- **方案 B（APF 185 秒连续稳定性测试，`data/apf_telemetry.csv`）**：连续稳定运行 **185.0 s**（> 3 分钟要求），采集 **9,946** 帧高频遥测数据，遍历房间四象限，于 `t=100.6 s` 触发死锁脱困并安全恢复，全程零碰撞零崩溃。

---

## 六、已知问题与排查建议

1. **多终端 DDS 域冲突**：若后台残留其他 ROS 2 Nav2 节点，请先清理进程或设置 `export ROS_DOMAIN_ID=42` 隔离通信域。
2. **仿真时钟同步**：所有节点均已通过 Launch 统一透传 `use_sim_time:=true`，手动单启节点时请保持一致。
3. **开源声明**：本功能包代码采用 Apache-2.0 协议；前期基础练习参考开源项目 `6-robot/wpr_simulation2` 与 `wp_map_tools`（BSD/Apache-2.0），并在报告参考文献中如实标注。
