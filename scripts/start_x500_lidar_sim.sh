#!/bin/bash
# 一键启动 x500 + Livox Mid-360 仿真
# 完整系统：Gazebo + PX4 + 桥接 + FastLIO2 + RViz

set -e

# 配置
SWARM_DIR="$HOME/Swarm_Drones"
PX4_DIR="$HOME/PX4-Autopilot"
DRONE_ID="1"  # PX4 instance ID

# 颜色
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m'

echo "========================================="
echo "x500 + Livox Mid-360 仿真启动"
echo "========================================="
echo ""

# 检查环境
echo "检查环境..."

if [ ! -d "$PX4_DIR" ]; then
    echo -e "${RED}错误: PX4-Autopilot 目录不存在${NC}"
    exit 1
fi

if [ ! -d "$SWARM_DIR" ]; then
    echo -e "${RED}错误: Swarm_Drones 目录不存在${NC}"
    exit 1
fi

echo -e "${GREEN}✓ 环境检查通过${NC}"
echo ""

# 检查是否已经在运行
if pgrep -x "px4" > /dev/null; then
    echo -e "${YELLOW}警告: PX4 已经在运行${NC}"
    echo "是否关闭现有实例并重新启动? (y/n)"
    read -r response
    if [ "$response" = "y" ]; then
        pkill px4
        sleep 2
    else
        echo "退出"
        exit 0
    fi
fi

# 创建日志目录
LOG_DIR="$SWARM_DIR/logs/sim_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"

echo "日志目录: $LOG_DIR"
echo ""

# ========================================
# 终端 1: Gazebo + PX4
# ========================================
echo "启动 Gazebo + PX4..."

gnome-terminal --title="Gazebo + PX4" -- bash -c "
    echo '========================================='
    echo '终端 1: Gazebo + PX4'
    echo '========================================='
    cd $PX4_DIR
    PX4_SYS_AUTOSTART=4001 \\
    PX4_GZ_MODEL_POSE='0,0,0.5' \\
    PX4_GZ_MODEL=x500_lidar_3d \\
    ./build/px4_sitl_default/bin/px4 -i $DRONE_ID 2>&1 | tee $LOG_DIR/px4.log
" &

# 等待 Gazebo 启动
echo -e "${YELLOW}等待 Gazebo 启动 (10秒)...${NC}"
sleep 10

# ========================================
# 终端 2: 查找 Gazebo 话题
# ========================================
gnome-terminal --title="查找 Gazebo 话题" -- bash -c "
    echo '========================================='
    echo '终端 2: 查找 Gazebo 话题'
    echo '========================================='
    sleep 5
    bash $SWARM_DIR/scripts/find_gazebo_topics.sh
" &

# 等待话题查找完成
echo -e "${YELLOW}等待话题查找完成 (5秒)...${NC}"
sleep 5

# ========================================
# 终端 3: ROS2 桥接 + FastLIO2
# ========================================
gnome-terminal --title="ROS2 桥接 + FastLIO2" -- bash -c "
    echo '========================================='
    echo '终端 3: ROS2 桥接 + FastLIO2'
    echo '========================================='

    # Source ROS2
    source /opt/ros/humble/setup.bash
    source $SWARM_DIR/install/local_setup.bash

    # 启动 launch 文件
    ros2 launch sensor_bridge x500_lidar_sim.launch.py \\
        fastlio:=true \\
        rviz:=true 2>&1 | tee $LOG_DIR/ros2.log
" &

# ========================================
# 终端 4: 监控话题
# ========================================
gnome-terminal --title="话题监控" --bash -c "
    echo '========================================='
    echo '终端 4: 话题监控'
    echo '========================================='
    echo ''
    echo '等待 ROS2 节点启动...'
    sleep 10

    source /opt/ros/humble/setup.bash
    source $SWARM_DIR/install/local_setup.bash

    clear
    echo '========================================='
    echo '话题监控'
    echo '========================================='
    echo ''
    echo 'LiDAR 话题:'
    ros2 topic hz /livox/lidar &
    LIDAR_HZ_PID=\$!

    echo ''
    echo '按 Ctrl+C 退出监控'
    wait \$LIDAR_HZ_PID
" &

# ========================================
# 完成
# ========================================
echo ""
echo "========================================="
echo -e "${GREEN}✓ 系统启动完成！${NC}"
echo "========================================="
echo ""
echo "已打开的终端:"
echo "  1. Gazebo + PX4"
echo "  2. 查找 Gazebo 话题"
echo "  3. ROS2 桥接 + FastLIO2 + RViz"
echo "  4. 话题监控"
echo ""
echo "========================================="
echo "使用说明"
echo "========================================="
echo ""
echo "1. 在 Gazebo 窗口中查看无人机"
echo ""
echo "2. 在 RViz 中查看点云和地图"
echo ""
echo "3. 发送起飞命令 (在终端 3 或新终端):"
echo "   ros2 topic pub --once /fmu/in/vehicle_command px4_msgs/msg/VehicleCommand \\"
echo "     '{command: 400, param1: 0.0, param2: 0.0, param3: 0.0, param4: 0.0, param5: 0.0, param6: 0.0, param7: 0.0}'"
echo ""
echo "4. 或使用 PX4 CLI (在终端 1):"
echo "   commander takeoff"
echo ""
echo "5. 查看日志:"
echo "   cat $LOG_DIR/*.log"
echo ""
echo "6. 停止所有进程:"
echo "   pkill -9 px4"
echo "   pkill -9 gz"
echo "   pkill -9 ros2"
echo ""
echo "========================================="
echo "调试提示"
echo "========================================="
echo ""
echo "如果看不到点云:"
echo "1. 检查 Gazebo 话题: gz topic -l | grep lidar"
echo "2. 检查 ROS2 话题: ros2 topic list | grep livox"
echo "3. 检查桥接配置: cat $SWARM_DIR/src/sensor_bridge/config/lidar_bridge.yaml"
echo ""
echo "如果 FastLIO2 报错:"
echo "1. 检查配置文件: $SWARM_DIR/src/algorithms/fast_lio/config/gazebo_mid360.yaml"
echo "2. 检查 TF 树: ros2 run tf2_tools view_frames"
echo "3. 查看错误日志: cat $LOG_DIR/ros2.log | grep ERROR"
echo ""
echo "========================================="
