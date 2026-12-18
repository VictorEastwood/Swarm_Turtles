#!/bin/bash
# 查找 Gazebo 传感器话题并生成桥接配置

set -e

echo "========================================="
echo "Gazebo 传感器话题查找工具"
echo "========================================="
echo ""

# 检查 Gazebo 是否运行
if ! pgrep -x "gz" > /dev/null; then
    echo "错误: Gazebo 未运行"
    echo "请先启动 Gazebo 仿真:"
    echo "  cd ~/PX4-Autopilot"
    echo "  PX4_GZ_MODEL=x500_lidar_3d make px4_sitl gz_x500"
    exit 1
fi

echo -e "✓ Gazebo 正在运行"
echo ""

# 查找 LiDAR 话题
echo "=== 查找 LiDAR 话题 ==="
LIDAR_TOPICS=$(gz topic -l | grep -i lidar || echo "未找到 LiDAR 话题")

if [ "$LIDAR_TOPICS" = "未找到 LiDAR 话题" ]; then
    echo "⚠ 未找到 LiDAR 话题"
    echo ""
    echo "可能原因:"
    echo "1. 模型未正确加载"
    echo "2. 传感器名称不匹配"
    echo "3. 模型文件配置错误"
    echo ""
    echo "调试方法:"
    echo "  gz model -l"
    echo "  gz sensor -l"
else
    echo "$LIDAR_TOPICS"
fi

echo ""
echo "=== 查找 IMU 话题 ==="
IMU_TOPICS=$(gz topic -l | grep -i imu || echo "未找到 IMU 话题")

if [ "$IMU_TOPICS" = "未找到 IMU 话题" ]; then
    echo "⚠ 未找到 IMU 话题"
else
    echo "$IMU_TOPICS"
fi

echo ""
echo "========================================="
echo "生成桥接配置"
echo "========================================="

# 获取第一个 LiDAR 话题
LIDAR_TOPIC=$(echo "$LIDAR_TOPICS" | head -n 1)

if [ -n "$LIDAR_TOPIC" ] && [ "$LIDAR_TOPIC" != "未找到 LiDAR 话题" ]; then
    echo ""
    echo "创建 LiDAR 桥接配置..."

    # 创建桥接配置目录
    BRIDGE_DIR="$HOME/Swarm_Drones/src/sensor_bridge/config"
    mkdir -p "$BRIDGE_DIR"

    # 生成桥接配置文件
    cat > "$BRIDGE_DIR/lidar_bridge.yaml" << EOF
# Gazebo LiDAR 话题桥接配置
# 自动生成于: $(date)

# LiDAR 点云数据
- ros_topic_name: "/livox/lidar"
  gz_topic_name: "$LIDAR_TOPIC"
  ros_type_name: "sensor_msgs/msg/PointCloud2"
  gz_type_name: "ignition.msgs.PointCloudPacked"
  direction: "GZ_TO_ROS"
EOF

    echo "✓ 配置文件已创建: $BRIDGE_DIR/lidar_bridge.yaml"
    echo ""
    echo "桥接配置内容:"
    cat "$BRIDGE_DIR/lidar_bridge.yaml"
else
    echo ""
    echo "⚠ 无法生成桥接配置: 未找到 LiDAR 话题"
fi

echo ""
echo "========================================="
echo "下一步操作"
echo "========================================="
echo ""

if [ -n "$LIDAR_TOPIC" ] && [ "$LIDAR_TOPIC" != "未找到 LiDAR 话题" ]; then
    echo "1. 启动话题桥接"
    echo "   ros2 run ros_gz_bridge parameter_bridge \\"
    echo "     --config-path $BRIDGE_DIR/lidar_bridge.yaml"
    echo ""
    echo "2. 验证话题"
    echo "   ros2 topic list | grep livox"
    echo "   ros2 topic hz /livox/lidar"
    echo ""
    echo "3. 启动 FastLIO2"
    echo "   ros2 launch fast_lio mapping.launch.py \\"
    echo "     config_file:=gazebo_mid360.yaml"
else
    echo "请先解决传感器话题问题"
    echo ""
    echo "调试命令:"
    echo "  gz model -l              # 查看加载的模型"
    echo "  gz sensor -l             # 查看传感器列表"
    echo "  gz topic -l              # 查看所有话题"
fi

echo ""
