#!/bin/bash
# ============================================================
# 工厂分布式智能巡检机器人系统 - 一键安装脚本
# 适用于 Ubuntu 24.04 + ROS2 Jazzy
# ============================================================
set -e

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m'

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN} 工厂分布式智能巡检机器人系统 安装脚本${NC}"
echo -e "${GREEN}========================================${NC}"

# 1. 检查 ROS2
if ! command -v ros2 &>/dev/null; then
    echo -e "${YELLOW}[1/6] 检测到未安装 ROS2，开始安装 ROS2 Jazzy...${NC}"

    # 添加 ROS2 GPG key
    sudo apt update && sudo apt install -y curl gnupg lsb-release software-properties-common
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

    sudo apt update
    sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions python3-rosdep python3-pip

    # 初始化 rosdep
    sudo rosdep init 2>/dev/null || true
    rosdep update

    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
    source /opt/ros/jazzy/setup.bash
    echo -e "${GREEN}ROS2 Jazzy 安装完成${NC}"
else
    echo -e "${GREEN}[1/6] ROS2 已安装: $(ros2 --version 2>&1 || echo 'detected')${NC}"
    source /opt/ros/jazzy/setup.bash 2>/dev/null || source /opt/ros/*/setup.bash 2>/dev/null || true
fi

# 2. 安装导航相关依赖
echo -e "${YELLOW}[2/6] 安装导航与 SLAM 依赖包...${NC}"
sudo apt install -y \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-nav2-map-server \
    ros-${ROS_DISTRO}-nav2-lifecycle-manager \
    ros-${ROS_DISTRO}-slam-toolbox \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-joint-state-publisher \
    ros-${ROS_DISTRO}-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-rviz2 \
    ros-${ROS_DISTRO}-gazebo-ros-pkgs \
    ros-${ROS_DISTRO}-gazebo-ros2-control \
    ros-${ROS_DISTRO}-ros2-control \
    ros-${ROS_DISTRO}-ros2-controllers \
    ros-${ROS_DISTRO}-tf-transformations \
    ros-${ROS_DISTRO}-nav2-behaviors \
    ros-${ROS_DISTRO}-nav2-controller \
    ros-${ROS_DISTRO}-nav2-planner \
    ros-${ROS_DISTRO}-nav2-recoveries \
    ros-${ROS_DISTRO}-nav2-waypoint-follower \
    2>/dev/null || echo -e "${YELLOW}部分包安装失败，尝试继续...${NC}"

# 3. 安装 Python 依赖
echo -e "${YELLOW}[3/6] 安装 Python 依赖...${NC}"
pip3 install --break-system-packages transforms3d numpy scipy matplotlib 2>/dev/null || \
pip3 install transforms3d numpy scipy matplotlib 2>/dev/null || true

# 4. 编译工作空间
echo -e "${YELLOW}[4/6] 编译 ROS2 工作空间...${NC}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# 安装依赖
rosdep install --from-paths src --ignore-src -r -y 2>/dev/null || true

# 编译
colcon build --symlink-install --packages-select \
    inspection_robot_description \
    inspection_robot_simulation \
    inspection_robot_slam \
    inspection_robot_nav \
    inspection_robot_patrol \
    inspection_robot_monitor \
    inspection_robot_bringup \
    2>&1 | tail -20

echo -e "${GREEN}[5/6] 编译完成${NC}"

# 5. Source 工作空间
echo "source ${SCRIPT_DIR}/install/setup.bash" >> ~/.bashrc
source "${SCRIPT_DIR}/install/setup.bash"

# 6. 创建必要目录
mkdir -p "${SCRIPT_DIR}/maps" "${SCRIPT_DIR}/logs"

echo -e "${GREEN}========================================${NC}"
echo -e "${GREEN} 安装完成！使用方法：${NC}"
echo -e "${GREEN}========================================${NC}"
echo -e ""
echo -e "${YELLOW}1. 启动完整仿真+导航系统:${NC}"
echo -e "   ros2 launch inspection_robot_bringup full_system.launch.py"
echo -e ""
echo -e "${YELLOW}2. 启动 SLAM 建图:${NC}"
echo -e "   ros2 launch inspection_robot_bringup slam_mapping.launch.py"
echo -e ""
echo -e "${YELLOW}3. 启动巡检任务:${NC}"
echo -e "   ros2 launch inspection_robot_bringup patrol_system.launch.py"
echo -e ""
echo -e "${YELLOW}4. 查看所有功能:${NC}"
echo -e "   ros2 launch inspection_robot_bringup demo_all_features.launch.py"
echo -e ""
