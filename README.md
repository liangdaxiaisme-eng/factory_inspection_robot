# 工厂分布式智能巡检机器人系统

> 本科毕业设计 — 智能制造工程专业

## 项目概述

本系统是一个基于 **ROS2 (Robot Operating System 2)** 的工厂分布式智能巡检机器人完整仿真系统。系统采用纯软件仿真，无需实体硬件，通过模拟激光雷达、里程计等传感器数据，在虚拟工厂环境中实现完整的自主巡检功能。

### 技术栈

| 组件 | 技术 |
|------|------|
| 操作系统 | Ubuntu 24.04 LTS |
| 中间件 | ROS2 Jazzy |
| 仿真环境 | 自研 Python 仿真器 (激光雷达+里程计+运动学) |
| 导航框架 | Nav2 (Navigation2) |
| SLAM | SLAM Toolbox |
| 定位 | AMCL (自适应蒙特卡罗定位) |
| 路径规划 | A* / Dijkstra (NavfnPlanner) |
| 局部避障 | DWB (Dynamic Window Based) 控制器 |
| 可视化 | RViz2 |
| 语言 | Python 3 / CMake |

---

## 功能模块详解

### 1. 环境地图构建功能

- **通过仿真激光雷达数据进行 SLAM 建图** — 使用 SLAM Toolbox，订阅仿真激光雷达 `/scan` 话题进行同步建图
- **生成 2D 栅格地图并保存** — 建图完成后通过 `ros2 run nav2_map_server map_saver_cli` 保存为 PGM+YAML 格式
- **支持地图编辑与加载** — Nav2 Map Server 支持加载已有地图用于导航

**实现文件:**
- `src/inspection_robot_slam/config/slam_params.yaml` — SLAM Toolbox 参数配置
- `src/inspection_robot_slam/launch/slam.launch.py` — SLAM 启动文件

**使用方法:**
```bash
ros2 launch inspection_robot_bringup slam_mapping.launch.py
```

---

### 2. 自主定位功能

- **基于激光雷达 + 里程计实现机器人实时定位** — AMCL 节点订阅 `/scan` 和 `/odom`
- **使用 AMCL / 粒子滤波算法匹配地图** — likelihood_field 激光模型，500~2000 粒子自适应
- **在 RViz 中实时显示位姿** — 通过 `/amcl_pose` 话题可视化

**实现文件:**
- `src/inspection_robot_nav/config/nav2_params.yaml` — AMCL 参数配置

**核心参数:**
```yaml
amcl:
  laser_model_type: "likelihood_field"
  max_particles: 2000
  min_particles: 500
  update_min_d: 0.25
  update_min_a: 0.2
```

---

### 3. 自主路径规划功能

- **基于 Nav2 实现全局路径规划** — Planner Server 节点
- **支持 A*、Dijkstra 等路径搜索算法** — NavfnPlanner，通过 `use_astar` 参数切换
- **动态生成从当前点到目标点的最优路径** — 代价地图 + 搜索算法

**实现文件:**
- `src/inspection_robot_nav/config/nav2_params.yaml` — Planner 配置

**算法选择:**
```yaml
planner_server:
  GridBased:
    plugin: "nav2_navfn_planner/NavfnPlanner"
    use_astar: true          # true=A*, false=Dijkstra
    allow_unknown: true
    use_diagonal_movement: true
```

---

### 4. 局部避障与运动控制

- **实时检测障碍物并动态调整路径** — 局部代价地图 + 激光雷达实时数据
- **支持 DWA、TEB 等局部路径跟踪算法** — DWB (Dynamic Window Based) 控制器实现 DWA 算法
- **平滑控制机器人速度与转向** — 速度采样 + 轨迹评分

**实现文件:**
- `src/inspection_robot_nav/config/nav2_params.yaml` — Controller 配置

**核心参数:**
```yaml
controller_server:
  FollowPath:
    plugin: "dwb_core::DWBLocalPlanner"
    max_vel_x: 0.5
    max_vel_theta: 1.0
    acc_lim_x: 1.5
    acc_lim_theta: 2.5
    sim_time: 1.7
    vx_samples: 20
    vtheta_samples: 20
```

---

### 5. 多点自动巡检功能

- **预设多个巡检点位（如 ABCDEF）** — YAML 配置文件定义 6 个巡检点
- **机器人按顺序自动导航** — Action Client 调用 Nav2 NavigateToPose
- **到达点位后可停留、标记完成** — 每个点位可配置不同停留时间
- **支持循环巡检模式** — `loop_patrol: true` 自动循环

**实现文件:**
- `src/inspection_robot_patrol/inspection_robot_patrol/patrol_manager.py` — 巡检管理节点
- `src/inspection_robot_patrol/config/waypoints.yaml` — 巡检点位配置

**巡检点位:**

| 编号 | 名称 | 坐标 | 描述 |
|------|------|------|------|
| A | 起点 | (0.0, 0.0) | 出发点/充电站 |
| B | 生产线A | (-1.5, 4.0) | 生产线A区域巡检 |
| C | 生产线B | (3.5, 5.0) | 生产线B区域巡检 |
| D | 仓库区 | (6.5, -1.5) | 仓库区安全巡检 |
| E | 质检台 | (2.0, -2.0) | 质检台区域巡检 |
| F | 办公区 | (-2.0, -1.0) | 办公区安全巡检 |

**控制服务:**
```bash
# 启动巡检
ros2 service call /start_patrol std_srvs/srv/Trigger

# 暂停巡检
ros2 service call /pause_patrol std_srvs/srv/Trigger

# 继续巡检
ros2 service call /resume_patrol std_srvs/srv/Trigger

# 停止巡检
ros2 service call /stop_patrol std_srvs/srv/Trigger

# 查看状态
ros2 service call /get_patrol_status std_srvs/srv/Trigger
```

---

### 6. 机器人状态监控功能

- **实时显示机器人位置、速度、航向** — `/odom` + `/cmd_vel` 订阅
- **显示路径、障碍物、激光点云** — MarkerArray 可视化
- **可视化地图与导航过程** — RViz2 多插件显示

**实现文件:**
- `src/inspection_robot_patrol/inspection_robot_patrol/status_monitor.py` — 状态监控节点
- `src/inspection_robot_monitor/rviz/inspection_monitor.rviz` — RViz 配置

**RViz 显示内容:**
- 栅格地图 (Map)
- 机器人模型 (RobotModel)
- 激光点云 (LaserScan)
- 全局路径 (Global Path - 绿色)
- 局部路径 (Local Path - 橙色)
- AMCL 粒子云
- 工厂环境标记
- 机器人状态标记
- 巡检点位标记
- TF 坐标系

---

### 7. 仿真硬件数据模拟功能

- **模拟激光雷达 /scan 数据** — 360 束激光，0.12~12m 范围，射线-线段求交
- **模拟里程计 /odom 数据** — 差速驱动运动学模型，50Hz 发布
- **模拟机器人底盘运动 /cmd_vel** — 接收 Twist 指令，限幅保护
- **完全软件仿真，无需实体硬件** — 纯 Python 实现

**实现文件:**
- `src/inspection_robot_simulation/inspection_robot_simulation/sim_robot.py` — 主仿真节点

**仿真工厂环境:**
- 外墙: 15m x 13m 矩形区域
- 生产线A/B: 2 个封闭生产区域
- 仓库区: 1 个存储区域
- 质检台: 1 个质检区域
- 办公区: 1 个办公区域
- 传送带: 1 个传送装置
- 设备柱: 1 个支撑柱

---

### 8. 系统模块化与通信功能

- **基于 ROS2 节点通信** — 所有功能模块为独立 ROS2 节点
- **话题、服务机制实现数据交互** — 发布/订阅 + 服务调用
- **导航、感知、控制模块解耦，结构清晰** — 7 个独立包

**节点架构:**
```
sim_robot (仿真节点)
  ├── /scan (LaserScan) ──→ amcl, slam_toolbox
  ├── /odom (Odometry) ──→ amcl, controller_server
  └── /cmd_vel (Twist) ←── controller_server

slam_toolbox (SLAM建图)
  └── /map (OccupancyGrid)

nav2_amcl (定位)
  └── /amcl_pose (PoseWithCovarianceStamped)

planner_server (路径规划)
  └── /plan (Path)

controller_server (局部控制)
  └── /local_plan (Path)

patrol_manager (巡检管理)
  ├── /start_patrol (Service)
  ├── /pause_patrol (Service)
  ├── /patrol_status (Topic)

task_scheduler (任务调度)
  ├── /alarm (Topic)
  └── /patrol_log (Topic)

status_monitor (状态监控)
  ├── /robot_status (Topic)
  └── /status_markers (MarkerArray)
```

**ROS2 包结构:**
```
factory_inspection_robot/
├── src/
│   ├── inspection_robot_description/    # URDF 模型
│   ├── inspection_robot_simulation/     # 仿真节点 (功能点7)
│   ├── inspection_robot_slam/           # SLAM 建图 (功能点1)
│   ├── inspection_robot_nav/            # 导航系统 (功能点2,3,4)
│   ├── inspection_robot_patrol/         # 巡检系统 (功能点5,6,9)
│   ├── inspection_robot_monitor/        # 可视化 (功能点6)
│   └── inspection_robot_bringup/        # 启动入口
├── scripts/
│   └── generate_map.py                  # 地图生成脚本
├── setup.sh                             # 一键安装脚本
└── README.md
```

---

### 9. 任务调度功能

- **支持启动、暂停、继续巡检任务** — 服务接口控制
- **记录巡检完成情况** — JSON 格式日志记录
- **异常情况（卡死、丢失定位）提示** — 自动检测 + 报警发布

**实现文件:**
- `src/inspection_robot_patrol/inspection_robot_patrol/task_scheduler.py` — 任务调度节点

**异常检测:**
- **卡死检测**: 10秒内移动距离 < 5cm 视为卡死
- **定位丢失**: AMCL 位置/航向协方差 > 0.5 视为定位精度下降
- **报警输出**: `/alarm` 话题，JSON 格式，含级别和时间戳

---

## 快速开始

### 环境要求

- Ubuntu 24.04 LTS
- ROS2 Jazzy (或 Humble)
- Python 3.10+

### 一键安装

```bash
cd factory_inspection_robot
chmod +x setup.sh
./setup.sh
```

### 手动安装

```bash
# 1. 安装 ROS2 (如未安装)
sudo apt install ros-jazzy-desktop python3-colcon-common-extensions

# 2. 安装依赖
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
                 ros-jazzy-robot-state-publisher ros-jazzy-xacro \
                 ros-jazzy-rviz2

# 3. 编译
cd factory_inspection_robot
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# 4. 设置环境
source install/setup.bash
```

### 启动系统

```bash
# 方式一: 启动完整系统 (推荐)
ros2 launch inspection_robot_bringup full_system.launch.py

# 方式二: 仅启动 SLAM 建图
ros2 launch inspection_robot_bringup slam_mapping.launch.py

# 方式三: 启动巡检系统 (需先有地图)
ros2 launch inspection_robot_bringup patrol_system.launch.py

# 方式四: 全功能演示
ros2 launch inspection_robot_bringup demo_all_features.launch.py
```

### 建图流程

```bash
# 1. 启动 SLAM 建图
ros2 launch inspection_robot_bringup slam_mapping.launch.py

# 2. 在 RViz2 中使用 "Nav2 Goal" 按钮发送目标点
#    机器人会自动移动并建图

# 3. 建图完成后保存地图
ros2 run nav2_map_server map_saver_cli -f factory_map
```

---

## 目录结构

```
factory_inspection_robot/
├── README.md                          # 本文档
├── setup.sh                           # 一键安装脚本
├── scripts/
│   └── generate_map.py                # 地图生成脚本
└── src/
    ├── inspection_robot_description/  # 功能点8: 机器人模型
    │   ├── package.xml
    │   ├── CMakeLists.txt
    │   ├── urdf/
    │   │   ├── inspection_robot.urdf.xacro     # 主 URDF
    │   │   └── inspection_robot_macros.urdf.xacro  # 宏定义
    │   ├── config/
    │   │   └── ros2_control.yaml       # ros2_control 配置
    │   ├── launch/
    │   │   └── display.launch.py       # 模型显示
    │   └── rviz/
    │
    ├── inspection_robot_simulation/   # 功能点7: 仿真
    │   ├── package.xml
    │   ├── setup.py
    │   ├── launch/
    │   │   └── sim_robot.launch.py
    │   └── inspection_robot_simulation/
    │       ├── __init__.py
    │       ├── sim_robot.py            # 主仿真节点
    │       ├── sim_lidar.py            # 激光雷达仿真
    │       ├── sim_odom.py             # 里程计仿真
    │       └── sim_factory_env.py      # 工厂环境可视化
    │
    ├── inspection_robot_slam/         # 功能点1: SLAM建图
    │   ├── package.xml
    │   ├── CMakeLists.txt
    │   ├── config/
    │   │   └── slam_params.yaml        # SLAM Toolbox 配置
    │   └── launch/
    │       └── slam.launch.py
    │
    ├── inspection_robot_nav/          # 功能点2,3,4: 导航
    │   ├── package.xml
    │   ├── CMakeLists.txt
    │   ├── config/
    │   │   └── nav2_params.yaml        # Nav2 完整配置
    │   ├── maps/
    │   │   ├── factory_map.yaml        # 地图配置
    │   │   └── factory_map.pgm         # 地图图片
    │   └── launch/
    │       └── nav2.launch.py
    │
    ├── inspection_robot_patrol/       # 功能点5,6,9: 巡检+监控
    │   ├── package.xml
    │   ├── setup.py
    │   ├── config/
    │   │   └── waypoints.yaml          # 巡检点位配置
    │   ├── launch/
    │   │   └── patrol.launch.py
    │   └── inspection_robot_patrol/
    │       ├── __init__.py
    │       ├── patrol_manager.py       # 巡检管理节点
    │       ├── task_scheduler.py       # 任务调度节点
    │       └── status_monitor.py       # 状态监控节点
    │
    ├── inspection_robot_monitor/      # 功能点6: 可视化
    │   ├── package.xml
    │   ├── CMakeLists.txt
    │   ├── rviz/
    │   │   └── inspection_monitor.rviz # RViz 配置
    │   └── launch/
    │       └── monitor.launch.py
    │
    └── inspection_robot_bringup/      # 启动入口
        ├── package.xml
        ├── CMakeLists.txt
        ├── maps/
        │   ├── factory_map.yaml
        │   └── factory_map.pgm
        └── launch/
            ├── full_system.launch.py       # 完整系统
            ├── slam_mapping.launch.py      # SLAM 建图
            ├── patrol_system.launch.py     # 巡检系统
            └── demo_all_features.launch.py # 全功能演示
```

---

## ROS2 话题/服务/Action 列表

### 话题 (Topics)

| 话题名 | 类型 | 发布者 | 订阅者 | 功能 |
|--------|------|--------|--------|------|
| `/scan` | sensor_msgs/LaserScan | sim_robot | amcl, slam_toolbox | 模拟激光雷达 |
| `/odom` | nav_msgs/Odometry | sim_robot | amcl, controller | 模拟里程计 |
| `/cmd_vel` | geometry_msgs/Twist | controller | sim_robot | 速度控制指令 |
| `/map` | nav_msgs/OccupancyGrid | map_server/slam | rviz | 地图数据 |
| `/amcl_pose` | geometry_msgs/PoseWithCovarianceStamped | amcl | task_scheduler | 定位结果 |
| `/plan` | nav_msgs/Path | planner | rviz | 全局路径 |
| `/local_plan` | nav_msgs/Path | controller | rviz | 局部路径 |
| `/patrol_status` | std_msgs/String | patrol_manager | — | 巡检状态 |
| `/patrol_progress` | std_msgs/Float32 | patrol_manager | — | 巡检进度 |
| `/robot_status` | std_msgs/String | status_monitor | — | 机器人状态 |
| `/alarm` | std_msgs/String | task_scheduler | — | 异常报警 |
| `/patrol_log` | std_msgs/String | task_scheduler | — | 巡检日志 |
| `/factory_markers` | visualization_msgs/MarkerArray | sim_factory_env | rviz | 工厂环境 |
| `/status_markers` | visualization_msgs/MarkerArray | status_monitor | rviz | 状态标记 |

### 服务 (Services)

| 服务名 | 类型 | 节点 | 功能 |
|--------|------|------|------|
| `/start_patrol` | std_srvs/Trigger | patrol_manager | 启动巡检 |
| `/pause_patrol` | std_srvs/Trigger | patrol_manager | 暂停巡检 |
| `/resume_patrol` | std_srvs/Trigger | patrol_manager | 继续巡检 |
| `/stop_patrol` | std_srvs/Trigger | patrol_manager | 停止巡检 |
| `/get_patrol_status` | std_srvs/Trigger | patrol_manager | 查询状态 |

### Action

| Action | 类型 | 服务器 | 客户端 | 功能 |
|--------|------|--------|--------|------|
| `/navigate_to_pose` | nav2_msgs/NavigateToPose | bt_navigator | patrol_manager | 导航到目标点 |

---

## TF 树结构

```
map
 └── odom (发布者: sim_robot / AMCL)
      └── base_link (发布者: sim_robot)
           ├── left_left_wheel_link (关节: continuous)
           ├── left_right_wheel_link (关节: continuous)
           ├── front_caster_link (关节: fixed)
           ├── rear_caster_link (关节: fixed)
           ├── tower_link (关节: fixed)
           │    └── lidar_link (关节: fixed)
           └── camera_link (关节: fixed)
```

---

## 故障排除

### Q: Nav2 节点启动失败
检查地图文件路径是否正确:
```bash
ls src/inspection_robot_bringup/maps/factory_map.yaml
```

### Q: 机器人不动
检查 `/cmd_vel` 是否有数据:
```bash
ros2 topic echo /cmd_vel
```

### Q: AMCL 定位不准
确保先用 SLAM 建图，然后加载正确的地图。

### Q: 编译失败
确保已 source ROS2 环境:
```bash
source /opt/ros/jazzy/setup.bash
```

---

## 许可证

MIT License

## 作者

智能制造工程专业本科毕业设计
