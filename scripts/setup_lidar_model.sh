#!/bin/bash
# 为 PX4 x500 添加 Livox Mid-360 激光雷达 - 快速设置脚本

set -e  # 遇到错误立即退出

echo "========================================="
echo "PX4 x500 + Livox Mid-360 设置脚本"
echo "========================================="

# 配置变量
PX4_MODELS_DIR="$HOME/PX4-Autopilot/Tools/simulation/gz/models"
SWARM_DIR="$HOME/Swarm_Drones"

# 颜色输出
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 检查 PX4 目录
if [ ! -d "$PX4_MODELS_DIR" ]; then
    echo -e "${YELLOW}警告: PX4-Autopilot 目录不存在${NC}"
    echo "请确保 PX4-Autopilot 位于: ~/PX4-Autopilot"
    exit 1
fi

echo -e "${GREEN}✓ 找到 PX4 目录${NC}"

# 创建模型目录
echo ""
echo "步骤 1: 创建模型目录..."

mkdir -p "$PX4_MODELS_DIR/lidar_mid360"
mkdir -p "$PX4_MODELS_DIR/x500_lidar_3d"
mkdir -p "$SWARM_DIR/src/sensor_bridge/config"
mkdir -p "$SWARM_DIR/src/sensor_bridge/launch"

echo -e "${GREEN}✓ 目录创建完成${NC}"

# 复制模型文件（如果已存在）
echo ""
echo "步骤 2: 复制模型文件..."

if [ -f "$SWARM_DIR/archived_from_px4/models/x500_lidar_3d/model.sdf" ]; then
    cp "$SWARM_DIR/archived_from_px4/models/x500_lidar_3d/model.sdf" \
       "$PX4_MODELS_DIR/x500_lidar_3d/model.sdf"
    cp "$SWARM_DIR/archived_from_px4/models/x500_lidar_3d/model.config" \
       "$PX4_MODELS_DIR/x500_lidar_3d/model.config"
    echo -e "${GREEN}✓ x500_lidar_3d 模型已复制${NC}"
else
    echo -e "${YELLOW}⚠ archived 模型文件不存在，需要手动创建${NC}"
fi

# 检查是否存在 lidar_mid360
if [ ! -f "$PX4_MODELS_DIR/lidar_mid360/model.sdf" ]; then
    echo ""
    echo -e "${YELLOW}⚠ lidar_mid360 模型不存在，需要创建${NC}"
    echo "请运行: python3 $SWARM_DIR/scripts/create_lidar_model.py"
fi

echo ""
echo "========================================="
echo "设置完成！"
echo "========================================="
echo ""
echo "下一步操作："
echo ""
echo "1. 创建 lidar_mid360 模型文件"
echo "   文件位置: $PX4_MODELS_DIR/lidar_mid360/"
echo ""
echo "2. 测试 Gazebo 仿真"
echo "   cd ~/PX4-Autopilot"
echo "   PX4_GZ_MODEL=x500_lidar_3d make px4_sitl gz_x500_lidar_3d"
echo ""
echo "3. 查找 Gazebo 话题"
echo "   gz topic -l | grep -E '(lidar|imu)'"
echo ""
echo "4. 创建话题桥接配置"
echo "   根据实际话题名称编辑配置文件"
echo ""
echo -e "${GREEN}详细技术路线: $SWARM_DIR/tutorial/技术路线_添加Livox激光雷达.md${NC}"
echo ""
