# Auto_Driving · 云衍小车 ROS 2 移动机器人开发与实验集

> ROS 2 Humble + ESP32 / PadBot E2 移动机器人全链路工程仓库：涵盖前期 ROS 2 基础训练、实车 `cmd_vel → HTTP` 无线控制、Gazebo 仿真建模、SLAM Toolbox 建图、Nav2 与人工势场 APF 双方案自主导航、实时 Web 监控控制台，以及面向派宝 E2 商用真机底盘的 RESTful 桥接后续迭代方案。

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20LTS-FC5214?logo=ubuntu)](https://ubuntu.com/)
[![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python)](https://www.python.org/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Classic%2011-F59E0B)](https://classic.gazebosim.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue)](./LICENSE)

---

## 目录

- [视觉效果与核心成果预览](#视觉效果与核心成果预览)
- [项目简介](#项目简介)
- [核心特性](#核心特性)
- [系统架构](#系统架构)
- [项目结构](#项目结构)
- [模块一览](#模块一览)
- [环境要求与依赖安装](#环境要求与依赖安装)
- [快速开始](#快速开始)
- [示例命令](#示例命令)
- [实测性能与关键参数](#实测性能与关键参数)
- [常见问题](#常见问题)
- [安全须知](#安全须知)
- [许可证与开源声明](#许可证与开源声明)

---

## 视觉效果与核心成果预览

### 实时 Web 监控与导航控制台

![Web Mission Control UI](docs/images/fig_web_ui.png)

### SLAM 高精建图与完整 TF 坐标链

| SLAM Toolbox 0.05m 建图与特征标注 | 完整 TF 坐标变换树 |
|---|---|
| ![SLAM HD Map](docs/images/fig_slam_map_hd.png) | ![TF Tree](docs/images/fig_tf_tree.png) |

### Nav2 与 APF 双方案实测定量对比

| 方案 A：Nav2 5 航点实测轨迹与误差统计 | 方案 B：APF 185 秒连续稳定性测试 |
|---|---|
| ![Nav2 Accuracy](docs/images/fig_chart_nav2_accuracy.png) | ![APF Stability](docs/images/fig_chart_apf_stability.png) |

---

## 项目简介

本仓库是一套递进式的 **ROS 2 + ESP32 移动机器人工程实验集合**，按“基础训练 → 实车控制 → 仿真建图与自主导航 → 综合交付”四层结构组织，每个阶段均为彼此独立、可直接构建的 colcon 工作空间：

- **前期准备与基础练习 `foundations`**：系统覆盖 ROS 2 节点通信、Python/XML/YAML 多格式 Launch、`/cmd_vel` 速度发布、激光雷达与 IMU 传感器数据处理、RoboCup 室内场景建图与多航点巡航，为后续实车与仿真开发奠定基础。
- **实验一 `lab01_http_car`**：打通 ROS 2 到真实硬件的控制闭环。针对 ESP32 云衍小车仅提供离散 HTTP 接口（`/forward`、`/back`、`/left`、`/right`、`/stop`）的特点，通过桥接节点将连续 `Twist` 速度指令翻译为 HTTP 请求，并配合上位机与固件双层超时看门狗保障失联停车。
- **实验二 `lab02_sim_slam_nav`**：在 Gazebo 8m × 8m 非对称封闭房间中构建差速底盘与 360° RPLIDAR 仿真系统，完成 SLAM Toolbox 异步建图，实现 **Nav2 工业级导航栈**（静态地图定位 / 实时 SLAM 联调）与 **APF 人工势场无地图避障** 双方案同场定量对比，并配套实时 Web 监控与航点下发控制台。
- **实验三（后续迭代方向）`lab03_padbot_e2_bridge`**：面向广州映博智能 **PadBot E2（派宝 E2）** 商用实体机器人底盘，弃用老旧 ROS 1 工控环境，在 Ubuntu 22.04 + ROS 2 Humble 上位机通过 HTTP RESTful API 实现真机状态监控、零移动接口探针诊断、实地 SLAM 建图与出图、单点/多点自主巡航及软限速防撞保护。
- **综合交付包 `final_deliverables`**：整合可独立编译的标准 ROS 2 功能包 `robot_final_project`、课程设计报告（PDF/DOCX）、3 分 58 秒高清演示视频、实测 CSV 数据集与地图文件。

> **说明**：本项目聚焦**移动机器人控制、SLAM 建图与自主导航**，不依赖 GPU / CUDA，也未使用深度学习网络模型，普通 CPU 环境即可流畅运行。

---

## 核心特性

### 前期准备与课程基础练习

- **节点与话题通信**：C++ `rclcpp` 节点生命周期、Publisher / Subscriber 异步消息传输与 Python / XML / YAML 三种 Launch 编排方式（`my_pkg`、`topic_pkg`）。
- **底盘与传感器控制**：`geometry_msgs/Twist` 速度控制（`vel_pkg`）、`sensor_msgs/LaserScan` 距离解析与反应式避障（`lidar_pkg`）、`sensor_msgs/Imu` 四元数转欧拉角与航向保持（`imu_pkg`）。
- **建图与航点巡航练习**：基于 RoboCup 家居仿真场景完成键盘遥控建图（`slam_pkg`）以及 Nav2 参数调优与多航点顺序巡航（`nav_pkg`）。

### 实验一：云衍实车 HTTP 控制链路

- **`cmd_vel → HTTP` 协议桥接**：订阅标准 `/cmd_vel` 话题，经死区判定后以 10 Hz 向车端发送离散运动指令。
- **键盘遥操作**：支持 `w/s/a/d/空格/q` 持续定频发布 `Twist`，避免触发超时保护。
- **双层安全看门狗**：上位机 0.5 s 未收到速度指令自动改发 `/stop`；车端 ESP32 固件 800 ms 无运动请求由 FreeRTOS 任务强制停车。
- **ESP32 车端固件**：集成 HTTP WebServer、电机方向驱动、U8g2 OLED 状态显示与内置网页控制端。
- **全链路可观测性**：配套 `cmd_vel_observer` 观察节点、`ros2 topic hz/echo` 以及绕过 ROS 的 `curl` 直连验证手段。

### 实验二：Gazebo 仿真、SLAM 建图与双方案自主导航

- **高保真仿真场景**：8 m × 8 m 非对称封闭房间（L 型走廊隔断 + 多组圆柱/方柱障碍），参数化差速底盘 URDF/Xacro 与 360° / 10 Hz RPLIDAR（含高斯测距噪声）。
- **SLAM 异步建图**：基于 SLAM Toolbox 扫描匹配、Ceres 后端优化与回环检测，输出 0.05 m 高分辨率栅格地图。
- **方案 A · Nav2 工业级导航**：集成 AMCL 粒子滤波定位、Global/Local 双层代价地图、NavFn 全局规划与 DWB 局部控制器，支持**已知静态地图导航**与**实时 SLAM 探索联调**两种模式。
- **方案 B · APF 人工势场避障**：全参数 YAML 配置化的轻量级反应式避障节点，基于距离平方反比斥力场平滑绕障，正前方距离小于 0.35 m 时触发原地自旋死锁脱困。
- **实时 Web 监控与导航控制台**：内置零前端构建依赖的 Web UI（`http://localhost:8088`），支持 2D 激光点云/轨迹/全局路径实时绘制、遥测 KPI 看板、一键下发 Nav2 航点与 E-STOP 急停。
- **自动化验证工具链**：支持一键编排录制、TF 树导出、高精地图特征标注与定量 CSV 采集。

### 实验三（后续迭代方向）：派宝 E2 真机 ROS 2 桥接与实地部署

- **跨代解耦架构**：外部 Ubuntu 22.04 + ROS 2 Humble 上位机通过以太网/Wi-Fi 调用 E2 底盘内置 `/robot/api/v1.0/...` HTTP RESTful API，彻底摆脱老旧 Ubuntu 18.04 + ROS 1 Melodic 限制。
- **标准 ROS 2 生态桥接**：`e2_bridge` 节点实时发布 `/e2/odom`、`/e2/map`、`/e2/plan`、`/e2/action_status`，广播 `map → base_footprint` TF 树（统一使用墙上时钟 `use_sim_time: False`），并配套 1:1 比例 RViz2 监控视图（`e2_view.rviz`）。
- **零移动安全诊断与防撞护栏**：提供 `e2_probe` 零移动接口探针脚本（自动校验连通性与协议字段）；桥接层内置 `/cmd_vel` 速度限幅与超时看门狗急停。
- **多航点巡航与离线 Mock 测试**：支持 `e2_waypoint_patrol` 多航点顺序巡检，内置 `e2_mock_server` 模拟器与 15 项 `pytest` 单元测试（解析兼容性、看门狗超时、限速、PGM/YAML 导出全覆盖）。

---

## 系统架构

```mermaid
flowchart TB
    subgraph P["前期准备 · foundations"]
        F1["my_pkg / topic_pkg / vel_pkg"] --> F2["lidar_pkg / imu_pkg"] --> F3["slam_pkg / nav_pkg"]
    end

    subgraph H["实验一 · 上位机 ROS 2 与实车控制 (lab01)"]
        T["car_teleop / topic pub"] -->|"/cmd_vel (Twist, 10 Hz)"| B["ros_http_bridge<br/>死区判定 + 0.5s 超时"]
        B -->|"HTTP GET /forward /back ..."| E["ESP32 WebServer<br/>FreeRTOS 800ms 看门狗"] --> M["电机 + U8g2 OLED"]
    end

    subgraph S["实验二 · Gazebo 仿真、SLAM 与双方案导航 (lab02)"]
        G["差速车 + RPLIDAR"] -->|"/odom, /rpl_scan"| SL["SLAM Toolbox"]
        SL -->|"/map"| NAV["Nav2<br/>AMCL + Costmap + NavFn + DWB"]
        G -->|"/rpl_scan"| APF["APF 势场避障<br/>YAML 参数化 + 死锁脱困"]
        NAV -->|"/cmd_vel"| G
        APF -->|"/cmd_vel"| G
        G & NAV --> UI["Web 监控控制台 :8088<br/>2D 态势 + 航点下发 + 急停"]
    end

    subgraph E2["实验三（后续迭代方向） · PadBot E2 真机桥接 (lab03)"]
        R2["ROS 2 Humble 上位机<br/>teleop / RViz2 / waypoint_patrol"] -->|"/cmd_vel, 2D Goal"| BR["yunyan_e2_bridge<br/>限速 + 看门狗 + 协议解析"]
        BR <-->|"HTTP RESTful /robot/api/v1.0"| BOT["PadBot E2 实体底盘<br/>内置 SLAM / 导航 / 多传感器避障"]
        BR -->|"/e2/odom, /e2/map, /e2/plan, TF"| R2
    end
```

---

## 项目结构

```text
Auto_Driving/
├── README.md                                  ← 本文件
├── LICENSE                                    ← Apache-2.0
├── .gitignore
├── docs/images/                               ← README 与报告高清配图
├── foundations/                               ← 前期准备与课程基础练习工作空间
│   ├── README.md                              ← 7 个基础包说明与运行手册
│   └── src/
│       ├── my_pkg/                            # 节点与日志基础
│       ├── topic_pkg/                         # 话题通信 + Python/XML/YAML Launch
│       ├── vel_pkg/                           # /cmd_vel 速度控制
│       ├── lidar_pkg/                         # 激光雷达数据解析与避障
│       ├── imu_pkg/                           # IMU 姿态解算与航向保持
│       ├── slam_pkg/                          # RoboCup 场景 SLAM 建图练习
│       └── nav_pkg/                           # Nav2 航点导航与参数调优练习
├── experiments/
│   ├── lab01_http_car/                        ← 实验一：实车控制工作空间
│   │   ├── README.md                          ← 数据流、指令映射与故障排查
│   │   ├── src/
│   │   │   ├── control_learn/                 # cmd_vel 订阅观察节点
│   │   │   └── yunyan_bringup/                # HTTP 桥接 + 键盘遥操作 + launch
│   │   └── firmware/
│   │       ├── README.md                      # 接线表 / HTTP 接口 / 安全设计
│   │       └── yunyan_car/
│   │           ├── yunyan_car.ino             # ESP32 Arduino 固件
│   │           └── wifi_credentials.h.example # Wi-Fi 凭据模板
│   ├── lab02_sim_slam_nav/                    ← 实验二：仿真、建图与自主导航工作空间
│   │   ├── README.md                          ← M1/M2/M3 运行手册
│   │   ├── src/
│   │   │   ├── yunyan_bringup/                # 键盘遥操作
│   │   │   ├── yunyan_sim/                    # Gazebo 仿真：URDF / world / RViz / launch
│   │   │   └── yunyan_nav/                    # SLAM / Nav2 / 参数化 APF / Web UI / 一体化 launch
│   │   └── scripts/                           # 编排录制、TF 树导出与高精地图标注脚本
│   └── lab03_padbot_e2_bridge/                ← 实验三（后续迭代方向）：派宝 E2 真机桥接工作空间
│       ├── README.md                          ← 派宝 E2 真机复现与建图导航 SOP 手册
│       ├── docs/e2_ver_1_0_1.md               ← 原厂《E2 用户手册》技术规范
│       ├── e2_maps/                           ← 实地建图导出的 PGM/YAML 地图目录
│       └── src/yunyan_e2_bridge/              # E2 RESTful 桥接、探针、巡航、Mock 与 15 项单元测试
└── final_deliverables/                        ← 课程综合交付包
    ├── robot_final_project/                   # 可独立编译、单命令复现的 ROS 2 标准包
    ├── README.md                              # 交付包验收与复现说明
    ├── report.pdf / report.docx               # 课程设计报告（含 9 张实测图表与误差分析）
    ├── presentation.pptx / presentation.pdf   # 18 页 16:9 课程综合汇报 PPT 与 PDF 预览
    ├── demo.mp4                               # 3 分 58 秒完整演示视频（1280×720 H.264）
    ├── maps/                                  # 栅格地图 pgm/yaml 与高精标注图
    ├── data/                                  # Nav2 与 APF 实测 CSV 数据及环境验证日志
    └── selection.docx                         # 第十一组（郝译朗、周宏博）选题确认与分工表
```

> 各独立工作空间下的 `build/`、`install/`、`log/` 为 colcon 构建产物，按需在本地生成，不入库。

---

## 模块一览

| 模块 | 目录 | 核心内容 | 状态 |
|---|---|---|---|
| **前期准备** | [`foundations/`](foundations/) | 7 个递进 ROS 2 C++ 基础包（节点、话题、速度、雷达、IMU、SLAM、航点导航） | ✅ 完成 |
| **实验一** | [`experiments/lab01_http_car/`](experiments/lab01_http_car/) | `cmd_vel → HTTP` 实车桥接、键盘遥操作、ESP32 固件与双层看门狗 | ✅ 完成 |
| **实验二** | [`experiments/lab02_sim_slam_nav/`](experiments/lab02_sim_slam_nav/) | Gazebo 仿真、SLAM 建图、Nav2/APF 三种自主导航模式与 Web 监控控制台 | ✅ 完成 |
| **实验三（后续迭代方向）** | [`experiments/lab03_padbot_e2_bridge/`](experiments/lab03_padbot_e2_bridge/) | 派宝 PadBot E2 商用真机底盘 ROS 2 RESTful 桥接、实地建图、巡航与离线 Mock 测试 | 🚀 迭代演进中 |
| **综合交付** | [`final_deliverables/`](final_deliverables/) | 独立标准功能包、设计报告 PDF/DOCX、演示视频与实测数据 | ✅ 完成 |

---

## 环境要求与依赖安装

| 类别 | 版本与说明 |
|---|---|
| 操作系统 | Ubuntu 22.04 LTS |
| ROS 版本 | ROS 2 Humble Desktop |
| Python | 3.10 |
| 构建工具 | `python3-colcon-common-extensions` |
| 仿真与导航 | Gazebo Classic 11、`slam_toolbox`、`navigation2`、`nav2_bringup`、`tf2_tools`、`xacro` |
| 固件开发 | Arduino IDE + ESP32 board package + [U8g2](https://github.com/olikraus/u8g2)（仅实验一） |
| 可选分析工具 | `ffmpeg`、`poppler-utils`、`python3-docx`、`matplotlib`、`opencv-python`、`pyyaml` |

### 安装 ROS 2 依赖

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

### 获取代码

```bash
git clone https://github.com/lifelinezzz90-cmd/Auto_Driving.git
cd Auto_Driving
export REPO_ROOT=$PWD
```

---

## 快速开始

> 本仓库各阶段均为**独立 colcon 工作空间**，进入对应目录执行一次构建即可。每个新终端运行节点前需执行 `source install/setup.bash`。

### 前期准备：课程基础练习工作空间

```bash
cd $REPO_ROOT/foundations
source /opt/ros/humble/setup.bash
# 如需运行 nav_pkg 的航点服务，先拉取第三方依赖：
# git clone https://github.com/6-robot/wp_map_tools.git src/wp_map_tools
colcon build --symlink-install
source install/setup.bash
```

常用基础练习启动命令：

```bash
# 1. 话题发布与订阅（支持 .py / .xml / .yaml 三种 Launch）
ros2 launch topic_pkg pub_sub.launch.py

# 2. 基础速度与传感器节点
ros2 run vel_pkg vel_node
ros2 run lidar_pkg lidar_behavior
ros2 run imu_pkg imu_behavior

# 3. RoboCup 场景 SLAM 建图与 Nav2 航点导航
ros2 launch slam_pkg slam.launch.py
ros2 launch nav_pkg waypoint_nav.launch.py
```

详细说明见 [`foundations/README.md`](foundations/README.md)。

---

### 实验一：ROS 2 无线控制云衍实车

**1. 构建工作空间**

```bash
cd $REPO_ROOT/experiments/lab01_http_car
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

**2. 固件配置与连通性测试**

```bash
# 首次烧录前配置本地 Wi-Fi 凭据（真实文件已被 .gitignore 排除）
cd $REPO_ROOT/experiments/lab01_http_car/firmware/yunyan_car
cp wifi_credentials.h.example wifi_credentials.h
# 填入 SSID 与密码后使用 Arduino IDE 烧录，小车 OLED 将显示 IPv4 地址

# 验证车端 HTTP 接口可达（务必保留 --noproxy '*'）
curl --noproxy '*' --max-time 2 http://192.168.31.11/stop
```

**3. 启动桥接与键盘遥操作**

```bash
# 终端 1：启动 HTTP 桥接节点（替换为小车实际 IP）
ros2 launch yunyan_bringup car.launch.py car_ip:=192.168.31.11

# 终端 2：启动键盘控制（w/s/a/d/空格/q）
ros2 run yunyan_bringup car_teleop
```

详细指令映射与硬件排查见 [`experiments/lab01_http_car/README.md`](experiments/lab01_http_car/README.md)。

---

### 实验二：Gazebo 仿真、SLAM 建图与双方案自主导航

**1. 构建工作空间**

```bash
cd $REPO_ROOT/experiments/lab02_sim_slam_nav
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

**2. 一体化单命令快速启动**

所有节点与参数已通过 YAML 与 `final_project.launch.py` 集成，一条命令即可同时启动 Gazebo、导航/建图/避障模块、RViz2 与实时 Web 控制台（`http://localhost:8088`）：

```bash
# 模式 1（默认）：Nav2 静态地图自主导航 + Web 控制台
ros2 launch yunyan_nav final_project.launch.py mode:=nav2

# 模式 2：SLAM Toolbox 实时在线建图 + Nav2 联调
ros2 launch yunyan_nav final_project.launch.py mode:=slam

# 模式 3：APF 人工势场无地图反应式避障
ros2 launch yunyan_nav final_project.launch.py mode:=apf
```

**3. 分阶段调试与验证**

如需按 M1 / M2 / M3 逐步调试或手动存图，可分终端运行：

```bash
# M1 · 基础仿真与遥控
ros2 launch yunyan_sim sim_bringup.launch.py
ros2 run yunyan_bringup car_teleop

# M2 · SLAM 在线建图与地图保存
ros2 launch yunyan_sim sim_bringup.launch.py
ros2 launch yunyan_nav slam_sim.launch.py
ros2 run nav2_map_server map_saver_cli -f src/yunyan_nav/maps/slam_room_map

# M3 · 三种导航模式独立启动（配合 sim_bringup.launch.py）
ros2 run yunyan_nav apf_avoidance --ros-args --params-file src/yunyan_nav/config/apf_params.yaml
ros2 launch yunyan_nav nav2_sim.launch.py
ros2 launch yunyan_nav nav2_sim.launch.py slam:=True
```

**4. 独立交付包干净环境复现**

若需在独立空白工作空间中验收交付包 `final_deliverables/robot_final_project/`：

```bash
mkdir -p ~/final_ws/src && cp -r $REPO_ROOT/final_deliverables/robot_final_project ~/final_ws/src/
cd ~/final_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select robot_final_project
source install/setup.bash
ros2 launch robot_final_project final_project.launch.py mode:=nav2
```

---

### 实验三（后续迭代方向）：派宝 E2 真机 ROS 2 桥接与部署

**1. 构建工作空间与运行单元测试**

```bash
cd $REPO_ROOT/experiments/lab03_padbot_e2_bridge
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 运行 15 项协议解析与安全护栏单元测试
python3 -m pytest src/yunyan_e2_bridge/test/test_e2_api.py -v
```

**2. 无真机离线 Mock 联调**

```bash
# 终端 1：启动内置 E2 HTTP Mock 模拟器（默认 127.0.0.1:8080）
ros2 run yunyan_e2_bridge e2_mock_server

# 终端 2：启动 ROS 2 桥接与 RViz2 监控视图
ros2 launch yunyan_e2_bridge e2_bringup.launch.py base_url:=http://127.0.0.1:8080
```

**3. 真机现场部署与巡航**

```bash
# 1. 零移动接口探针诊断（替换为现场 E2 底盘实际 IP）
ros2 run yunyan_e2_bridge e2_probe --base-url http://192.168.10.10:8080

# 2. 启动真机桥接与 RViz2（use_sim_time 自动设为 False）
ros2 launch yunyan_e2_bridge e2_bringup.launch.py base_url:=http://192.168.10.10:8080

# 3. 执行多航点自主巡航（航点配置见 config/e2_waypoints.yaml）
ros2 run yunyan_e2_bridge e2_waypoint_patrol
```

完整真机安全红线、上电点检清单、实地建图 SOP 与故障码排查见 [`experiments/lab03_padbot_e2_bridge/README.md`](experiments/lab03_padbot_e2_bridge/README.md)。

---

## 示例命令

```bash
# —— 前期准备 (foundations) ——
ros2 launch topic_pkg pub_sub.launch.py
ros2 launch slam_pkg slam.launch.py
ros2 launch nav_pkg waypoint_nav.launch.py

# —— 实验一 (lab01_http_car) ——
curl --noproxy '*' --max-time 2 http://192.168.31.11/stop
ros2 launch yunyan_bringup car.launch.py car_ip:=192.168.31.11
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}}'
ros2 run control_learn cmd_vel_observer

# —— 实验二 (lab02_sim_slam_nav) ——
ros2 launch yunyan_nav final_project.launch.py mode:=nav2
ros2 launch yunyan_nav final_project.launch.py mode:=slam
ros2 launch yunyan_nav final_project.launch.py mode:=apf
python3 scripts/export_tf_tree.py
python3 scripts/generate_hd_map.py

# —— 实验三 · 后续迭代方向 (lab03_padbot_e2_bridge) ——
ros2 run yunyan_e2_bridge e2_mock_server
ros2 run yunyan_e2_bridge e2_probe --base-url http://127.0.0.1:8080
ros2 launch yunyan_e2_bridge e2_bringup.launch.py base_url:=http://127.0.0.1:8080
ros2 run yunyan_e2_bridge e2_waypoint_patrol
```

---

## 实测性能与关键参数

### 实验二定量评测汇总

| 实验模块 | 核心指标 | 实测结果 | 原始数据 |
|---|---|---|---|
| **SLAM Toolbox 异步建图** | 分辨率 / 栅格尺寸 / 几何精度 | `0.05 m/px`，160×160 像素，8m×8m 外墙正交无重影 | [`final_deliverables/maps/`](final_deliverables/maps/) |
| **方案 A · Nav2 5 航点导航** | 成功率 / 平均位置误差 / 最小净空 | **5/5（100%）**，均值 **0.242 m**，总里程 **12.84 m**，最小净空 **0.27 m** | [`nav2_trials.csv`](final_deliverables/data/nav2_trials.csv) |
| **方案 B · APF 无地图避障** | 连续运行时长 / 采样帧数 / 脱困 | 连续 **185.0 s**，**9,946** 帧采样，`t=100.6 s` 死锁脱困恢复，**零碰撞** | [`apf_telemetry.csv`](final_deliverables/data/apf_telemetry.csv) |
| **实时 Web 控制台** | 刷新频率 / 核心交互 | `http://localhost:8088`，5 Hz 2D 态势画布 + 一键下发航点 + E-STOP | [`web_dashboard.py`](experiments/lab02_sim_slam_nav/src/yunyan_nav/yunyan_nav/web_dashboard.py) |

### 关键配置参数

| 参数 | 所在位置 | 默认值 | 含义 |
|---|---|---|---|
| `http_server_ip` | `car.launch.py` | `192.168.31.11` | 实验一小车 IP 地址 |
| `command_timeout` | `ros_http_bridge` | `0.5 s` | 上位机超时停车阈值 |
| `COMMAND_TIMEOUT_MS` | ESP32 固件 | `800 ms` | 车端 FreeRTOS 兜底停车时间 |
| `deadzone` | `ros_http_bridge` | `0.1` | 线/角速度死区判定阈值 |
| `resolution` | SLAM 建图配置 | `0.05 m/px` | 栅格地图分辨率 |
| `max_laser_range` | SLAM 建图配置 | `12.0 m` | 激光有效测距，覆盖 8m × 8m 全场 |
| `forward_speed` | `apf_params.yaml` | `0.18 m/s` | APF 巡航前进线速度 |
| `repulsion_max_dist` | `apf_params.yaml` | `0.80 m` | APF 斥力场有效影响半径 |
| `deadlock_dist` | `apf_params.yaml` | `0.35 m` | 正前方死锁原地自旋触发距离 |
| `port` | `dashboard_params.yaml` | `8088` | Web 监控控制台监听端口 |

---

## 常见问题

**Q1：`ros2 topic pub` 控制实车时为什么要加 `-r 10`？**  
实验一桥接节点设有 0.5 s 超时保护，发布频率低于 2 Hz 时会反复触发停机，表现为走走停停。务必使用 `-r 10` 或 `car_teleop`。

**Q2：多终端运行 Nav2 时提示 `There may be more than one action server` 或目标被拒绝？**  
后台残留有其他 ROS 2 Nav2 进程导致默认 `ROS_DOMAIN_ID=0` 冲突。先清理残留进程，或执行 `export ROS_DOMAIN_ID=42` 隔离通信域即可解决。

**Q3：仿真中地图不动、激光点乱飞或 TF 缺失 `map → odom`？**  
请确认所有节点统一开启 `use_sim_time:=true`，且建图（SLAM Toolbox）与静态定位（AMCL）仅运行其一，避免同时广播 `map → odom`。可用 `ros2 run tf2_tools view_frames` 核验 TF 链。

**Q4：实车 `curl` 失败但浏览器能打开车机网页？**  
终端配置了 `http_proxy`。执行 `curl` 时加 `--noproxy '*'` 即可；桥接节点内部已默认绕过系统代理。

**Q5：如何打开新版 Web 监控与导航控制台？**  
使用 `final_project.launch.py` 启动实验二后会自动拉起 `web_dashboard` 节点，浏览器访问 `http://localhost:8088` 即可实时查看激光点云、轨迹并下发 Nav2 航点。

---

## 安全须知

- **软件保护不能替代硬件急停**：实车测试必须保留物理电源开关与人工断电手段。
- **首次实车联调请架空车轮**：确认前进、后退与左右转向映射正确后再落地运行。
- **退出规范**：遥控结束按 `q` 或 `Ctrl-C`，节点会自动补发全零速度指令使小车在 0.5 s 内安全驻停。

---

## 许可证与开源声明

- 本仓库原创代码采用 [Apache License 2.0](./LICENSE)。
- `foundations/` 中的 `slam_pkg` 与 `nav_pkg` 仿真模型与场景参考开源项目 [6-robot/wpr_simulation2](https://github.com/6-robot/wpr_simulation2) 与 [6-robot/wp_map_tools](https://github.com/6-robot/wp_map_tools)（BSD / Apache-2.0 协议），仅用于课程基础练习与仿真学习。
