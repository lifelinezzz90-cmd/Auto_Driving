# 《机器人技术与 ROS 2 应用开发》课程期末大作业设计报告

> **班级与组别**：2026级计算机科学与技术（专升本）1班 · 第十一组（郝译朗、周宏博）  
> **自拟题目**：基于 ROS 2 与 Nav2/APF 双方案的移动机器人仿真建图、自主导航与避障系统设计（对应备选题目第 02 题拓展）  
> **完整排版版本**：[`report.pdf`](./report.pdf) · [`report.docx`](./report.docx)（严格按附录 A 撰写，6 章 + 11 篇参考文献 + 11 张带采集条件标注的实测图表）

---

## 1　题目与任务分析

### 1.1 选题背景与意义

移动机器人的自主建图与无碰撞导航是智能机器人系统的核心能力。在《机器人技术与 ROS 2 应用开发》课程学习中，我们前期通过 foundations 模块完成了节点通信、话题发布/订阅、速度控制、激光雷达与 IMU 传感器解析、基础建图与航点巡航等单元练习，并在实验一（lab01_http_car）中打通了 ROS 2 上位机到 ESP32 云衍实车的 HTTP 控制链路。然而，分散的单元知识尚未形成从环境建模、同步定位与建图（SLAM）到自主路径规划与实时可视化监控的完整闭环。

为此，本团队在备选题目第 02 题“基于 Nav2 的机器人单点自主导航、定点到达与碰撞避障功能实现”的基础上进行工程化拓展，自拟题目为《基于 ROS 2 与 Nav2/APF 双方案的移动机器人仿真建图、自主导航与避障系统设计》。系统不仅实现了标准 Nav2 工业级导航栈（静态地图定位导航 + SLAM 实时联调），还自主研发了轻量级人工势场法（APF）无地图避障节点进行同场对比，并配套构建了实时 Web 监控与航点下发控制台（Mission Control UI），使算法原理、运行状态与定量误差均可观测、可复现。

### 1.2 任务分解与技术路线

整个大作业按“基础准备 → 仿真建模 → 建图验证 → 双方案导航 → 监控 UI 与定量评测”五个阶段推进：（1）仿真环境构建：使用 URDF/Xacro 建立差速两轮云衍小车运动学模型与 360° 10Hz RPLIDAR 激光雷达，搭建 8m×8m 非对称封闭房间（含 L 型隔断与多组柱体障碍）；（2）SLAM 在线建图：配置 SLAM Toolbox 异步位姿图优化参数，生成 0.05m 分辨率栅格地图并验证完整 TF 坐标链；（3）方案 A（Nav2）导航：集成 map_server、AMCL 粒子滤波、双层代价地图、NavFn 全局规划与 DWB 局部控制器，完成 5 组跨障碍物航点定点到达测试；（4）方案 B（APF）避障：实现基于距离平方反比斥力场与正前方死锁脱困机制的反应式避障节点，完成 185 秒（>3 分钟）连续稳定性压力测试；（5）工程封装与 UI 优化：所有话题与阈值集中写入 YAML 配置文件，通过单条 ros2 launch 命令一键复现，并提供内置 Web 遥测控制台。

![图 1　系统总体技术路线图（从前期基础到仿真双方案导航与真机迭代）](../docs/images/fig_roadmap.png)

**图 1　系统总体技术路线图（从前期基础到仿真双方案导航与真机迭代）**

*（数据来源：项目架构设计；涵盖 foundations、lab01、lab02（M1–M3）及 lab03 派宝 E2 后续迭代全链路）*

## 2　技术与方案设计

### 2.1 ROS 2 五类通信机制架构设计

本系统综合运用了 ROS 2 的节点（Node）、话题（Topic）、服务（Service）、动作（Action）与参数（Parameter）五类通信机制，按实时性与交互语义严格分工：（1）话题（Topic）用于高频异步数据流传输，包括激光雷达扫描 /rpl_scan（10Hz）、里程计 /odom、速度控制指令 /cmd_vel、地图 /map 及全局规划路径 /plan；（2）动作（Action）用于耗时且需实时反馈与取消能力的导航任务，本系统通过 NavigateToPose 动作接口向 bt_navigator 下发目标位姿并监听剩余距离反馈与最终到达状态码；（3）服务（Service）用于瞬时请求-响应操作，如 map_saver_cli 调用地图保存服务、Nav2 生命周期管理器（lifecycle_manager）触发各节点 configure/activate 状态切换；（4）参数（Parameter）集中配置于 config/ 下的 YAML 文件中（nav2_params.yaml、mapper_params_online_async.yaml、apf_params.yaml、dashboard_params.yaml），消除源码硬编码，便于对照实验调参。

### 2.2 TF 坐标变换链构成与发布分工

精确的坐标系变换是 SLAM 与自主导航的前提。本系统构建了符合 REP-105 标准的完整 TF 树：map → odom → base_footprint → base_link → laser_link（及左右驱动轮/万向轮连杆）。各段变换的发布职责明确：（1）map → odom：静态地图导航模式下由 AMCL 节点根据粒子滤波匹配结果动态发布，用于消除里程计长期累积漂移；在线建图模式下由 slam_toolbox 节点根据扫描匹配与回环优化结果发布，两者互斥运行；（2）odom → base_footprint：由 Gazebo 差速驱动插件（libgazebo_ros_diff_drive.so）根据左右轮编码器积分实时发布，反映底盘在局部里程计坐标系下的连续平滑运动；（3）base_footprint → base_link → laser_link：由 robot_state_publisher 节点解析 yunyan_car.urdf.xacro 中的 fixed joint 发布静态刚体变换（/tf_static），保证激光雷达点云能够准确投影至机器人底盘与地图坐标系。

### 2.3 SLAM 与 Nav2 核心原理及双方案对比

在建图环节，SLAM Toolbox 采用异步位姿图优化（Async Pose Graph Optimization）架构：前端通过相关扫描匹配（Correlation Scan Matching）对齐连续激光帧以提供局部里程计约束，后端在机器人重访历史区域时触发回环检测（Loop Closure），利用 Ceres 非线性最小二乘求解器对全局位姿图进行松弛优化，从而在 8m×8m 封闭房间内有效消除闭环重影与墙壁扭曲。

在自主导航环节，系统设计了方案 A（Nav2 工业级导航栈）与方案 B（自研 APF 人工势场避障）双方案进行同场对比。Nav2 由行为树导航器（bt_navigator）统一编排：AMCL 利用自适应蒙特卡洛粒子滤波完成全局定位；全局/局部代价地图（Costmap 2D）结合静态地图与实时雷达点云进行障碍物膨胀（inflation_radius=0.45m）；NavFn 规划器在全局代价地图上搜索最短无碰撞路径；DWB 局部控制器在速度空间采样候选圆弧轨迹并综合路径贴合度、目标朝向与障碍物代价选出最优 /cmd_vel；遇到卡滞时由行为树触发 spin/backup 恢复行为。相比之下，方案 B（APF）无需任何先验地图与定位节点，直接对前方 [-90°, +90°] 扇区内落入斥力半径（r_max=0.80m）的激光点计算距离平方反比斥力，叠加恒定前进引力生成平滑转向角速度，并在正前方 [-30°, +30°] 距离小于 0.35m 时触发原地自旋死锁脱困。两者详细对比见表 2.1。

## 3　实现过程

### 3.1 前期基础准备与实验一实车控制衔接

在进入实验二（期末大作业核心）之前，团队按递进路线完成了两阶段工程铺垫：第一阶段（foundations/）独立构建了 7 个 ROS 2 C++ 基础功能包（my_pkg、topic_pkg、vel_pkg、lidar_pkg、imu_pkg、slam_pkg、nav_pkg），覆盖节点通信、Python/XML/YAML 多格式 Launch、激光与 IMU 数据解析以及 RoboCup 家居场景建图与三航点闭环巡航；第二阶段（experiments/lab01_http_car/）实现了 ROS 2 上位机到 ESP32 云衍实车的无线控制闭环，通过 ros_http_bridge 将 10Hz /cmd_vel 翻译为离散 HTTP 控制指令，并设计了上位机 0.5s 超时 + 车端 FreeRTOS 800ms 看门狗的双层失联保护（架构见图 2），为后续仿真与真机迁移奠定了扎实的工程基础。

![图 2　实验一 ROS 2 上位机到 ESP32 云衍实车无线控制与双层安全看门狗架构图](../docs/images/slide_lab01_arch.png)

**图 2　实验一 ROS 2 上位机到 ESP32 云衍实车无线控制与双层安全看门狗架构图**

*（数据来源：experiments/lab01_http_car 工程设计；支持 10Hz 协议翻译、ProxyHandler 代理绕过与双层超时保护）*

### 3.2 仿真环境搭建与验证

本系统在 Ubuntu 22.04 LTS 与 ROS 2 Humble Desktop 环境下开发与测试，仿真引擎为 Gazebo Classic 11。在 yunyan_sim（及独立交付包 robot_final_project）中，使用 Xacro 参数化定义了两轮差速驱动小车模型（轮距 0.26m、车轮半径 0.05m、底盘半径约 0.16m），顶置 360° 扫描范围、0.15m–12.0m 量程、10Hz 频率且叠加高斯测距噪声（σ=0.01m）的 RPLIDAR 激光雷达。测试世界 slam_room.world 为 8m×8m 封闭房间，内部布置了 L 型非对称走廊隔断墙、左下分流墙以及 4 组圆柱/方柱静态障碍物，用以打破环境对称性、避免 AMCL 定位歧义并充分考验路径绕障能力。

![图 3　ROS 2 Humble 节点列表、话题列表与 map→base_link 实时 TF 变换终端验证](../docs/images/fig_env_terminal.png)

**图 3　ROS 2 Humble 节点列表、话题列表与 map→base_link 实时 TF 变换终端验证**

*（数据来源：data/env_verification.txt；采集条件：Ubuntu 22.04 + ROS 2 Humble，Gazebo 仿真时钟，ROS_DOMAIN_ID=42）*

![图 4　系统完整 TF 坐标变换拓扑树（map → odom → base_footprint → base_link → laser_link）](../docs/images/fig_tf_tree.png)

**图 4　系统完整 TF 坐标变换拓扑树（map → odom → base_footprint → base_link → laser_link）**

*（数据来源：ros2 run tf2_tools view_frames 实测导出；采集条件：Gazebo + SLAM Toolbox 运行态，仿真时钟）*

### 3.3 标准功能包结构与 YAML 参数化设计

为满足工程规范与“单条命令一键复现”要求，我们将实验二完整整合为标准 ament_python 功能包 robot_final_project/，包含 launch/、config/、urdf/、worlds/、maps/、rviz/ 与源码目录。所有节点统一通过 final_project.launch.py 启动，支持 mode:=nav2（默认静态地图导航）、mode:=slam（实时建图联调）与 mode:=apf（人工势场避障）三种模式，并同步拉起实时 Web 控制台。

关键参数全部集中写入 config/*.yaml，取值依据如下：（1）地图分辨率 resolution = 0.05 m/pixel：在 8m×8m 场景下仅需 160×160 栅格即可清晰表征 0.35m 柱体与薄隔断墙，兼顾碰撞检测精度与 Costmap 更新帧率；（2）雷达最大有效量程 max_laser_range = 12.0 m：大于房间对角线长度（11.31m），保证任意位置扫描均能观测到封闭外墙以提升扫描匹配与 AMCL 粒子收敛速度；（3）APF 斥力影响半径 repulsion_max_dist = 0.80 m、死锁脱困阈值 deadlock_dist = 0.35 m：结合底盘半径（0.16m）与 0.18m/s 巡航速度下的制动距离，在 0.80m 处提前平滑转向，在 0.35m 处留出约 0.19m 安全余量执行原地自旋脱困。

### 3.4 关键代码与实时 Web 控制台 UI 实现

APF 避障节点（apf_avoidance.py）在扫描回调中对前方半球激光点计算斥力场并执行死锁优先判别，核心逻辑如下：

此外，针对传统 RViz2 配置复杂、不便直观演示与快捷控制的问题，我们基于 Python 标准库 ThreadingHTTPServer 与 rclpy 开发了零前端构建依赖的实时 Web 控制台（web_dashboard.py，端口 8088）。控制台以 5Hz 轮询 /api/state，在 HTML5 Canvas 上实时渲染 8m×8m 场地、激光点云、历史轨迹与 Nav2 全局路径，右侧提供位姿/速度/障碍距离 KPI 卡片、安全状态灯、预设航点一键下发与红色 E-STOP 紧急制动按钮（如图 5 所示）。

![图 5　云衍 ROS 2 实时 Web 监控与导航控制台界面（Mission Control UI，http://localhost:8088）](../docs/images/fig_web_ui.png)

**图 5　云衍 ROS 2 实时 Web 监控与导航控制台界面（Mission Control UI，http://localhost:8088）**

*（数据来源：web_dashboard.py 实时遥测界面；采集条件：ROS 2 Humble，Gazebo 仿真时钟，5Hz 状态刷新）*

## 4　实验与结果分析

### 4.1 实验一：SLAM Toolbox 在线建图与精度评估

在 Gazebo 8m×8m 房间中启动 SLAM Toolbox 异步在线建图，遥控小车沿顺时针与内部走廊遍历全部区域并完成闭环回环，随后通过 map_saver_cli 导出 slam_room_map.pgm 与 slam_room_map.yaml。如图 6 所示，生成地图栅格尺寸为 160×160 像素，分辨率 0.05m/pixel，物理覆盖约 8.0m×8.0m；外围 90° 正交封闭外墙笔直无重影，L 型隔断墙、左下分流墙及 4 组柱体障碍物的几何中心与仿真真值高度吻合。在模式 2（SLAM+Nav2 联调）验证中（图 7），机器人能够在未知区域一边拓展栅格地图一边实时规划绕障路径，并成功通过 map_saver_cli 落盘验证地图 slam_live_verified.pgm。

![图 6　SLAM Toolbox 0.05m 分辨率建图成果与 8m×8m 场景几何特征双联标注图](../docs/images/fig_slam_map_hd.png)

**图 6　SLAM Toolbox 0.05m 分辨率建图成果与 8m×8m 场景几何特征双联标注图**

*（数据来源：maps/slam_room_map.{pgm,yaml}；采集条件：SLAM Toolbox 异步位姿图优化，仿真时钟，雷达最大量程 12.0m）*

![图 7　方案 A（模式 2）SLAM Toolbox 与 Nav2 实时联调在线拓展建图关键帧](../docs/images/fig_slam_live.png)

**图 7　方案 A（模式 2）SLAM Toolbox 与 Nav2 实时联调在线拓展建图关键帧**

*（数据来源：ROS 2 /map、/global_costmap/costmap、/plan、/rpl_scan 实时渲染；采集条件：仿真时钟，slam:=True）*

### 4.2 实验二：方案 A（Nav2）5 航点定量到达精度与避障分析

在静态地图导航模式下（AMCL + Costmap + NavFn + DWB），在 8m×8m 房间内选取 5 个跨越 L 型隔断与静态障碍物的典型航点（G1 右侧走廊 → G2 右上通道 → G3 上方长廊 → G4 左侧通道 → G5 返回原点），通过 NavigateToPose 动作客户端依次自动下发目标并实时采集 AMCL 位姿、行驶里程与最小障碍物净空，原始记录保存在 data/nav2_trials.csv 与 data/nav2_trajectory.csv，统计结果见表 4.1。

定量分析表明：5 组跨障碍物导航任务全部成功（成功率 100%），总行驶里程 12.84 m，平均单程耗时 26.0 s，全程最小障碍物净空为 0.27 m（大于底盘半径 0.16 m），实现了零碰撞安全绕障。位置到达误差分布在 0.138 m 至 0.390 m 之间（均值 0.242 m），航向误差均值 13.4°。误差归因如下：（1）Nav2 配置文件中 simple_goal_checker 设定的 xy_goal_tolerance 为 0.25 m、yaw_goal_tolerance 为 0.25 rad（约 14.3°），机器人一旦进入容差球即判定到达并提前驻停；（2）G2（右上通道，误差 0.390 m）邻近右上角方柱障碍物（2.6, 2.2）的代价地图膨胀边缘，DWB 控制器在障碍物斥力代价与目标贴合代价之间折中，同时受 AMCL 粒子滤波位姿估计方差与刹车惯性滑行影响，导致最终停靠点略偏向开阔侧。若需进一步提高定点精度，可将 xy_goal_tolerance 収紧至 0.10 m 并适当降低进近阶段最大线速度。

![图 8　Nav2 静态地图导航中途关键帧（全局绿线、代价地图膨胀层、激光点云与实时遥测）](../docs/images/fig_nav2_planning.png)

**图 8　Nav2 静态地图导航中途关键帧（全局绿线、代价地图膨胀层、激光点云与实时遥测）**

*（数据来源：ROS 2 /map、/global_costmap/costmap、/local_costmap/costmap、/plan、/rpl_scan 实时渲染；采集条件：仿真时钟）*

![图 9　方案 A（Nav2）5 航点实测轨迹、到达位置误差、安全净空与耗时定量统计图](../docs/images/fig_chart_nav2_accuracy.png)

**图 9　方案 A（Nav2）5 航点实测轨迹、到达位置误差、安全净空与耗时定量统计图**

*（数据来源：data/nav2_trials.csv 与 data/nav2_trajectory.csv；采集条件：Gazebo 仿真时钟，AMCL 实时定位，5 组独立航点）*

### 4.3 实验三：方案 B（APF）185 秒连续稳定性与死锁脱困分析

为验证系统在无先验地图下的长期连续运行稳定性（满足任务要求 ≥3 分钟不崩溃、不碰撞），启动 apf_avoidance 节点并连续运行 185.0 秒，共采集 9946 组高频遥测数据（data/apf_telemetry.csv）。统计显示：全过程处于安全巡航（CRUISE）状态 6914 帧（69.5%），势场主动避障（AVOID）状态 2771 帧（27.9%），死锁脱困（DEADLOCK）状态 261 帧（2.62%）；全程 360° 最小障碍物净空保持在 0.31 m 以上，未发生任何碰撞或节点异常退出。

尤为值得关注的是 t = 100.6 s 处的真实死锁脱困案例：当小车在右上方窄角（x=3.52m, y=3.08m）同时受到外墙与方柱障碍物双侧夹击时，正前方最近障碍距离降至 0.32 m（低于 deadlock_dist=0.35 m）。APF 节点立即将线速度清零（linear.x=0.0 m/s），比较左右斥力后向开阔侧施加 0.6 rad/s 原地自旋角速度；至 t = 103.3 s 时正前方距离恢复至 0.50 m，至 t = 106.0 s 顺利脱离死角进入 1.11 m 开阔巡航区，充分验证了势场避障与死锁保护逻辑的有效性。

![图 10　方案 B（APF 人工势场）无地图实时激光斥力射线与避障运行关键帧](../docs/images/fig_apf_vector.png)

**图 10　方案 B（APF 人工势场）无地图实时激光斥力射线与避障运行关键帧**

*（数据来源：ROS 2 /rpl_scan、/odom、/cmd_vel 实时渲染；采集条件：仿真时钟，r_max=0.80m，deadlock=0.35m）*

![图 11　方案 B（APF）185 秒连续稳定性测试全房间漫游轨迹与距离/速度响应曲线](../docs/images/fig_chart_apf_stability.png)

**图 11　方案 B（APF）185 秒连续稳定性测试全房间漫游轨迹与距离/速度响应曲线**

*（数据来源：data/apf_telemetry.csv（9,946 组实测采样）；采集条件：Gazebo 仿真时钟，连续运行 185 秒，零碰撞零崩溃）*

## 5　问题与改进

### 5.1 开发与复现过程中的典型问题排查

（1）多终端默认 DDS 域冲突导致 Nav2 拒收导航目标：初次复现实验时，NavigateToPose 客户端报出 “Ignoring unexpected goal response. There may be more than one action server” 警告且目标返回失败码。按照“先查节点与话题”原则执行 ros2 node list 后，发现后台残留有先前课程练习启动的 nav2_container，造成默认 ROS_DOMAIN_ID=0 下存在两个 bt_navigator 实例。通过在启动环境前清理残留进程或指定独立 ROS_DOMAIN_ID=42 隔离通信域后，5 组航点任务全部一次通过。

（2）仿真时钟同步与 TF 链断裂排查：在早期联调中曾出现 RViz2 地图不更新与激光点抖动现象。通过 ros2 run tf2_tools view_frames 检查 TF 树并核对参数，确认原因为部分节点未统一开启 use_sim_time:=true，导致系统时钟与 Gazebo /clock 存在偏差；此外在静态导航模式下需确保 slam_toolbox 已关闭，防止其与 AMCL 同时广播 map→odom 引发位姿跳变。统一在 Launch 文件中向下透传 use_sim_time:=true 并互斥加载定位模块后问题彻底消除。

（3）APF 局部极小值与墙角死锁：纯横向斥力在面对正前方垂直墙面或对称墙角时容易因左右斥力抵消而发生原地振荡甚至贴墙。通过引入正前方 [-30°, +30°] 独立安全扇区与 0.35m 死锁阈值，并在触发时停止前进、向斥力较小一侧执行定速自旋，有效解决了墙角卡死问题。

（4）Wayland 桌面环境下可视化采集与交互受限：Ubuntu 22.04 默认 Wayland 会话限制常规 X11 截屏工具直接抓取桌面。本团队一方面通过订阅 ROS 2 原生话题实现跨桌面环境的实时多图层渲染与数据落盘，另一方面开发了基于浏览器的 Web 监控控制台（:8088），显著提升了演示与调试体验。

### 5.2 当前不足与改进方向

当前系统仍存在三方面改进空间：第一，Nav2 定点停靠精度受默认容差限制（均值 0.242m），后续可结合分阶段减速与更紧容差参数进一步优化至 0.05m 以内；第二，目前仿真场景障碍物均为静态，后续可在 Gazebo 中加入移动行人插件以测试动态避障与局部重规划响应；第三，面向商用实体机器人迁移，团队已在仓库中完成了实验三（experiments/lab03_padbot_e2_bridge：派宝 PadBot E2 真机 ROS 2 Humble RESTful 桥接包），彻底摆脱原厂老旧 Ubuntu 18.04 + ROS 1 环境，集成零移动探针 e2_probe（6/6 核心 RESTful 接口 200 OK，延迟 1.2–3.8 ms）、看门狗限速与多航点巡航，15 项 pytest 单元测试全部通过（0.98 s），后续将在实地场景中完成真机闭环部署与长时续航评测。

## 6　总结与体会

通过本次为期四周的期末大作业，本团队完成了从前期 ROS 2 单元基础练习（foundations）、实车 HTTP 通信桥接（lab01）到 Gazebo 仿真建模、SLAM 建图、Nav2/APF 双方案自主导航与实时 Web 监控控制台（lab02 / robot_final_project）的完整工程闭环。在技术能力上，不仅深入理解了节点通信、TF 变换链、异步位姿图优化与代价地图膨胀等核心机理，更掌握了“先看话题数据、再查 TF 拓扑、最后核对仿真时钟与通信域”的系统化排障方法论。

在工程素养方面，团队严格践行了 YAML 参数与源码解耦、单命令 Launch 编排、Git 版本规范管理以及以真实 CSV 实验数据支撑报告结论的科研工程习惯。后续将继续深入学习多传感器融合（激光 + IMU/视觉里程计）、动态环境路径规划与嵌入式实车部署，将本课程所学转化为解决实际机器人工程问题的扎实能力。

## 参考文献

[1] Open Robotics. ROS 2 Humble Hawksbill Documentation [EB/OL]. https://docs.ros.org/en/humble/, 2024.

[2] Macenski S, Martín F, White R, et al. The Marathon 2: A Navigation System [C]//IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS). 2020: 2718-2725.

[3] Macenski S, Jambrecic I. SLAM Toolbox: SLAM for the dynamic world [J]. Journal of Open Source Software, 2021, 6(61): 2783.

[4] Fox D, Burgard W, Thrun S. The dynamic window approach to collision avoidance [J]. IEEE Robotics & Automation Magazine, 1997, 4(1): 23-33.

[5] Khatib O. Real-time obstacle avoidance for manipulators and mobile robots [J]. The International Journal of Robotics Research, 1986, 5(1): 90-98.

[6] Thrun S, Burgard W, Fox D. Probabilistic Robotics [M]. Cambridge, MA: MIT Press, 2005.

[7] Koenig N, Howard A. Design and use paradigms for Gazebo, an open-source multi-robot simulator [C]//IEEE/RSJ IROS. 2004: 2149-2154.

[8] 张新宇. 机器人操作系统（ROS2）入门与实践 [M]. 配套开源仿真与 B 站课程: https://www.bilibili.com/video/BV1oz421v7tB.

[9] 桑欣（鱼香ROS）. ROS 2 机器人开发：从入门到实践 [M]. 北京: 机械工业出版社, 2024. 在线文档: https://fishros.org.cn.

[10] 6-robot. wpr_simulation2 & wp_map_tools (BSD/Apache-2.0 Open Source Projects) [EB/OL]. https://github.com/6-robot/wpr_simulation2, 2024.（仅用于前期 foundations/ 课程练习场景参考）

[11] 广州映博智能科技有限公司（PADBOT）. E2 模块化开发平台用户手册（V1.0.0）[Z]. 2024.（用于实验三派宝 E2 真机桥接接口规范）
