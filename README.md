# Auto_Driving · 云衍小车 ROS 2 全栈开发与期末大作业仓库

> 《机器人技术与 ROS 2 应用开发》完整工程仓库：涵盖 **前期基础练习（`foundations/`）** → **实验一实车 HTTP 控制（`lab01_http_car`）** → **实验二 / 期末大作业仿真建图、Nav2 & APF 双方案自主导航与 Web 监控 UI（`lab02_sim_slam_nav`）** → **课程期末大作业标准交付包（`final_deliverables/`）**。

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20LTS-FC5214?logo=ubuntu)](https://ubuntu.com/)
[![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python)](https://www.python.org/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Classic%2011-F59E0B)](https://classic.gazebosim.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue)](./LICENSE)

---

## 视觉效果与核心成果预览

### 1. 实时 Web 监控与导航控制台（Mission Control UI · `:8088`）
![Web Mission Control UI](docs/images/fig_web_ui.png)

### 2. SLAM 0.05m 高精建图 & 完整 TF 坐标链
| SLAM Toolbox 建图与特征标注 | 完整 TF 坐标变换树 (`tf2_tools view_frames`) |
|---|---|
| ![SLAM HD Map](docs/images/fig_slam_map_hd.png) | ![TF Tree](docs/images/fig_tf_tree.png) |

### 3. 双方案定量评测（Nav2 5 航点 100% 到达 vs APF 185 秒连续零碰撞）
| 方案 A：Nav2 5 航点实测轨迹与误差统计 | 方案 B：APF 185 秒连续稳定性测试 |
|---|---|
| ![Nav2 Accuracy](docs/images/fig_chart_nav2_accuracy.png) | ![APF Stability](docs/images/fig_chart_apf_stability.png) |

---

## 仓库总体架构（四阶段递进）

```mermaid
flowchart LR
    F["0. foundations/<br/>前期准备与课程基础练习<br/>(my/topic/vel/lidar/imu/slam/nav)"]
    L1["1. experiments/lab01_http_car/<br/>实验一：ESP32 实车控制<br/>(cmd_vel → HTTP + 双层看门狗)"]
    L2["2. experiments/lab02_sim_slam_nav/<br/>实验二（期末大作业核心）<br/>(Gazebo + SLAM + Nav2/APF + Web UI)"]
    D["3. final_deliverables/<br/>期末大作业标准交付包<br/>(robot_final_project + report + demo.mp4)"]

    F --> L1 --> L2 --> D
```

---

## 仓库目录结构

```text
Auto_Driving/
├── README.md                                  ← 本文件
├── LICENSE                                    ← Apache-2.0
├── docs/images/                               ← README 展示与报告高清配图
├── foundations/                               ← 【前期准备与课程练习版块】原 ROS2_Final_Assignment
│   ├── README.md                              ← 7 个基础功能包学习路径与运行命令
│   └── src/
│       ├── my_pkg/                            # 1. ROS 2 节点与日志基础
│       ├── topic_pkg/                         # 2. 话题通信 + Python/XML/YAML Launch
│       ├── vel_pkg/                           # 3. /cmd_vel 差速速度发布
│       ├── lidar_pkg/                         # 4. LaserScan 数据解析与避障逻辑
│       ├── imu_pkg/                           # 5. IMU 四元数解算与航向保持
│       ├── slam_pkg/                          # 6. RoboCup 室内场景 SLAM 建图练习
│       └── nav_pkg/                           # 7. Nav2 参数配置与多航点巡航练习
├── experiments/
│   ├── lab01_http_car/                        ← 【实验一】ESP32 云衍实车 HTTP 桥接与固件
│   │   ├── README.md
│   │   ├── src/                               # control_learn、yunyan_bringup
│   │   └── firmware/                          # ESP32 Arduino 固件 + FreeRTOS 看门狗
│   └── lab02_sim_slam_nav/                    ← 【实验二 / 期末大作业】仿真建图、双方案导航与 Web UI
│       ├── README.md
│       ├── src/
│       │   ├── yunyan_bringup/                # 键盘遥操作
│       │   ├── yunyan_sim/                    # 8m×8m 仿真世界 + URDF/Xacro + RViz2
│       │   └── yunyan_nav/                    # SLAM、Nav2、YAML 参数化 APF、Web 控制台、一体化 Launch
│       └── scripts/                           # 自动化录制、TF 树导出与高精地图标注脚本
└── final_deliverables/                        ← 【课程期末大作业完整交付物清单（表 3 & 附录 A）】
    ├── robot_final_project/                   # 可在干净环境独立编译、单命令复现的 ROS 2 标准包
    ├── README.md                              # 交付物运行与复现说明
    ├── report.pdf                             # 课程设计报告 PDF（附录 A 六章 + 参考文献 + 9 张图表）
    ├── report.docx                            # 课程设计报告 DOCX 源文件
    ├── demo.mp4                               # 3 分 58 秒高清演示视频（1280×720 H.264，5.75 MB）
    ├── maps/                                  # slam_room_map.{pgm,yaml} + slam_live_verified + HD 标注图
    ├── data/                                  # nav2_trials.csv、nav2_trajectory.csv、apf_telemetry.csv、env_verification.txt
    └── selection.docx                         # 选题确认与团队分工表
```

---

## 实验二（期末大作业）实测定量结果

| 实验模块 | 核心指标 | 实测结果 | 数据文件 |
|---|---|---|---|
| **SLAM Toolbox 异步建图** | 地图分辨率 / 物理覆盖 / 闭环效果 | `0.05 m/px`，160×160 栅格，8m×8m 外墙正交无重影 | [`final_deliverables/maps/`](final_deliverables/maps/) |
| **方案 A · Nav2 5 航点导航** | 成功率 / 平均位置误差 / 最小净空 | **5/5 (100%)**，均值 **0.242 m**，总里程 **12.84 m**，最小净空 **0.27 m** | [`nav2_trials.csv`](final_deliverables/data/nav2_trials.csv) |
| **方案 B · APF 无地图避障** | 连续运行时长 / 采样帧数 / 死锁脱困 | 连续 **185.0 s**（>3 min），**9,946** 帧，`t=100.6s` 死锁自旋脱困成功，**零碰撞** | [`apf_telemetry.csv`](final_deliverables/data/apf_telemetry.csv) |
| **实时 Web 控制台 UI** | 刷新频率 / 功能支持 | `http://localhost:8088`，5 Hz 2D 态势画布 + 一键下发 Nav2 航点 + E-STOP 急停 | [`web_dashboard.py`](experiments/lab02_sim_slam_nav/src/yunyan_nav/yunyan_nav/web_dashboard.py) |

---

## 环境要求与一键快速开始

### 1. 安装 ROS 2 Humble 与导航依赖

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

### 2. 一条命令复现期末大作业（实验二）

```bash
git clone https://github.com/lifelinezzz90-cmd/Auto_Driving.git
cd Auto_Driving/experiments/lab02_sim_slam_nav
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 一键启动 Gazebo + 导航/建图/避障 + RViz2 + Web 控制台 (http://localhost:8088)
ros2 launch yunyan_nav final_project.launch.py mode:=nav2   # 模式 1: Nav2 静态地图导航（默认）
ros2 launch yunyan_nav final_project.launch.py mode:=slam   # 模式 2: SLAM 实时建图 + Nav2 联调
ros2 launch yunyan_nav final_project.launch.py mode:=apf    # 模式 3: APF 人工势场无地图避障
```

> 若仅需验收标准交付包，请直接查看 [`final_deliverables/README.md`](final_deliverables/README.md) 使用 `robot_final_project/` 独立编译启动。

### 3. 前期练习与实验一

- **前期基础练习**：详见 [`foundations/README.md`](foundations/README.md)（7 个递进 ROS 2 C++ 功能包）
- **实验一（实车 HTTP 控制）**：详见 [`experiments/lab01_http_car/README.md`](experiments/lab01_http_car/README.md)

---

## 常见问题（FAQ）

- **Q1：多终端运行时 Nav2 报错 `There may be more than one action server`？**  
  后台残留其他 Nav2 进程导致默认 DDS 域冲突。请先清理旧进程，或执行 `export ROS_DOMAIN_ID=42` 隔离通信域。
- **Q2：仿真中地图不动或激光点乱飞？**  
  需确保所有节点统一开启 `use_sim_time:=true`，且静态导航（AMCL）与建图（SLAM Toolbox）互斥运行，避免同时发布 `map → odom`。
- **Q3：如何打开新版 UI 控制台？**  
  运行 `final_project.launch.py` 后会自动拉起 `web_dashboard` 节点，浏览器访问 `http://localhost:8088` 即可实时监控与交互控制。

---

## 许可证与开源声明

- 本仓库原创代码采用 [Apache License 2.0](./LICENSE)。
- `foundations/` 中的 `slam_pkg` 与 `nav_pkg` 仿真模型参考开源项目 [6-robot/wpr_simulation2](https://github.com/6-robot/wpr_simulation2) 与 [6-robot/wp_map_tools](https://github.com/6-robot/wp_map_tools)（BSD/Apache-2.0），仅用于课程学习与基础练习。
