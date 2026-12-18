#!/usr/bin/env python3
"""
生成 Livox Mid-360 3D 激光雷达 Gazebo 模型文件

用法:
    python3 create_lidar_model.py [--output-dir PATH]
"""

import os
import argparse
from pathlib import Path

# Livox Mid-360 技术规格
LIVOX_SPECS = {
    'name': 'Livox Mid-360',
    'fov_horizontal': 360,      # 水平视场角 (度)
    'fov_vertical': 59,         # 垂直视场角 (度)
    'range_min': 0.1,           # 最小距离 (米)
    'range_max': 100.0,         # 最大距离 (米)
    'update_rate': 10,          # 更新频率 (Hz)
    'horizontal_samples': 640,  # 水平采样点数
    'vertical_samples': 16,     # 垂直采样层数
    'point_rate': 200000,       # 点频 (点/秒)
    'accuracy': 2.0,            # 精度 (厘米)
}

def create_model_sdf():
    """生成 lidar_mid360/model.sdf 文件"""

    # 计算角度 (转换为弧度)
    h_fov = LIVOX_SPECS['fov_horizontal']
    v_fov = LIVOX_SPECS['fov_vertical']
    h_angle_min = -3.14159  # -180 度
    h_angle_max = 3.14159   # +180 度
    v_angle_min = -v_fov / 2 * 3.14159 / 180
    v_angle_max = v_fov / 2 * 3.14159 / 180

    sdf_content = f'''<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="lidar_mid360">
    <link name="lidar_link">
      <pose>0 0 0 0 0 0</pose>

      <!-- 惯性参数 -->
      <inertial>
        <pose>0 0 0.02 0 0 0</pose>
        <mass>0.265</mass>
        <inertia>
          <ixx>0.001</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.001</iyy>
          <iyz>0</iyz>
          <izz>0.001</izz>
        </inertia>
      </inertial>

      <!-- 碰撞体积 -->
      <collision name="collision">
        <pose>0 0 0.02 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.044</radius>
            <length>0.04</length>
          </cylinder>
        </geometry>
      </collision>

      <!-- 视觉外观 -->
      <visual name="visual">
        <pose>0 0 0.02 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>0.044</radius>
            <length>0.04</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>0.2 0.2 0.2 1</ambient>
          <diffuse>0.2 0.2 0.2 1</diffuse>
        </material>
      </visual>

      <!-- Livox Mid-360 3D 激光雷达传感器 -->
      <sensor name="livox_mid360" type="gpu_ray">
        <pose>0 0 0.04 0 0 0</pose>
        <always_on>1</always_on>
        <update_rate>{LIVOX_SPECS['update_rate']}</update_rate>
        <visualize>true</visualize>

        <ray>
          <scan>
            <!-- 水平扫描 (360度) -->
            <horizontal>
              <samples>{LIVOX_SPECS['horizontal_samples']}</samples>
              <resolution>1</resolution>
              <min_angle>{h_angle_min}</min_angle>
              <max_angle>{h_angle_max}</max_angle>
            </horizontal>

            <!-- 垂直扫描 (59度视场角) -->
            <vertical>
              <samples>{LIVOX_SPECS['vertical_samples']}</samples>
              <resolution>1</resolution>
              <min_angle>{v_angle_min}</min_angle>
              <max_angle>{v_angle_max}</max_angle>
            </vertical>
          </scan>

          <!-- 距离范围 -->
          <range>
            <min>{LIVOX_SPECS['range_min']}</min>
            <max>{LIVOX_SPECS['range_max']}</max>
            <resolution>0.01</resolution>
          </range>

          <!-- 噪声模型 -->
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>0.02</stddev>
          </noise>
        </ray>

        <!-- Gazebo 插件 -->
        <plugin filename="libgz-sim-lidar-system.so" name="livox_lidar_plugin">
          <output_type>pointcloud</output_type>
        </plugin>
      </sensor>
    </link>
  </model>
</sdf>
'''

    return sdf_content


def create_model_config():
    """生成 lidar_mid360/model.config 文件"""

    config_content = '''<?xml version="1.0"?>
<model>
  <name>Livox Mid-360 3D LiDAR</name>
  <version>1.0</version>
  <sdf version='1.9'>model.sdf</sdf>

  <author>
    <name>Swarm Drones Project</name>
    <email>info@swarm-drones.com</email>
  </author>

  <description>
    Livox Mid-360 3D LiDAR sensor for Gazebo simulation.

    Specifications:
    - Field of View: 360° (H) × 59° (V)
    - Detection Range: 0.1 - 100 m
    - Point Rate: 200,000 points/sec
    - Accuracy: ±2 cm

    This model simulates the Livox Mid-360 for SLAM and navigation
    in multi-drone swarm scenarios.
  </description>
</model>
'''

    return config_content


def create_x500_lidar_3d_sdf():
    """生成 x500_lidar_3d/model.sdf 文件"""

    sdf_content = '''<?xml version="1.0" encoding="UTF-8"?>
<sdf version='1.9'>
  <model name='x500_lidar_3d'>
    <static>false</static>

    <!-- 引用标准 x500 模型 -->
    <include merge='true'>
      <uri>x500</uri>
    </include>

    <!-- 添加 Livox Mid-360 激光雷达 -->
    <include merge='true'>
      <uri>model://lidar_mid360</uri>
      <pose>0.12 0 0.28 0 0 0</pose>
    </include>

    <!-- 固定连接 -->
    <joint name="LidarJoint" type="fixed">
      <parent>base_link</parent>
      <child>lidar_link</child>
      <pose relative_to="base_link">0.12 0 0.28 0 0 0</pose>
    </joint>
  </model>
</sdf>
'''

    return sdf_content


def create_x500_lidar_3d_config():
    """生成 x500_lidar_3d/model.config 文件"""

    config_content = '''<?xml version="1.0"?>
<model>
  <name>x500 with Livox Mid-360 3D LiDAR</name>
  <version>1.0</version>
  <sdf version='1.9'>model.sdf</sdf>

  <author>
    <name>PX4 Autopilot Project + Swarm Drones</name>
    <email>info@px4.io</email>
  </author>

  <description>
    PX4 x500 quadcopter equipped with Livox Mid-360 3D LiDAR sensor.

    The LiDAR is mounted on top of the quadcopter at position (0.12, 0, 0.28)
    relative to the base_link frame, providing 360° horizontal and 59° vertical
    field of view for SLAM-based navigation and obstacle avoidance.

    Integration:
    - FastLIO2 for LiDAR-inertial odometry
    - PX4 for flight control
    - ROS2 for middleware
  </description>
</model>
'''

    return config_content


def main():
    parser = argparse.ArgumentParser(
        description='生成 Livox Mid-360 激光雷达 Gazebo 模型文件'
    )
    parser.add_argument(
        '--output-dir',
        default=None,
        help='PX4 模型目录路径 (默认: ~/PX4-Autopilot/Tools/simulation/gz/models)'
    )
    parser.add_argument(
        '--models',
        nargs='+',
        choices=['lidar_mid360', 'x500_lidar_3d', 'all'],
        default=['all'],
        help='要创建的模型'
    )

    args = parser.parse_args()

    # 确定输出目录
    if args.output_dir:
        output_dir = Path(args.output_dir)
    else:
        output_dir = Path(__file__).parent  # 脚本所在目录

    print("=" * 60)
    print("Livox Mid-360 Gazebo 模型生成器")
    print("=" * 60)
    print(f"输出目录: {output_dir}")
    print()

    # 确定要创建的模型
    models = args.models
    if 'all' in models:
        models = ['lidar_mid360', 'x500_lidar_3d']

    # 创建模型文件
    for model in models:
        print(f"创建模型: {model}")

        if model == 'lidar_mid360':
            model_dir = output_dir / 'lidar_mid360'
            model_dir.mkdir(parents=True, exist_ok=True)

            # 创建 model.sdf
            sdf_file = model_dir / 'model.sdf'
            with open(sdf_file, 'w') as f:
                f.write(create_model_sdf())
            print(f"  ✓ {sdf_file}")

            # 创建 model.config
            config_file = model_dir / 'model.config'
            with open(config_file, 'w') as f:
                f.write(create_model_config())
            print(f"  ✓ {config_file}")

        elif model == 'x500_lidar_3d':
            model_dir = output_dir / 'x500_lidar_3d'
            model_dir.mkdir(parents=True, exist_ok=True)

            # 创建 model.sdf
            sdf_file = model_dir / 'model.sdf'
            with open(sdf_file, 'w') as f:
                f.write(create_x500_lidar_3d_sdf())
            print(f"  ✓ {sdf_file}")

            # 创建 model.config
            config_file = model_dir / 'model.config'
            with open(config_file, 'w') as f:
                f.write(create_x500_lidar_3d_config())
            print(f"  ✓ {config_file}")

    print()
    print("=" * 60)
    print("✓ 模型文件创建完成！")
    print("=" * 60)
    print()
    print("下一步操作:")
    print()
    print("1. 验证模型文件")
    print(f"   ls {output_dir}/lidar_mid360/")
    print(f"   ls {output_dir}/x500_lidar_3d/")
    print()
    print("2. 测试 Gazebo 仿真")
    print("   cd ~/PX4-Autopilot")
    print("   PX4_GZ_MODEL=x500_lidar_3d make px4_sitl gz_x500")
    print()
    print("3. 查看传感器话题")
    print("   gz topic -l | grep -E '(lidar|imu)'")
    print()


if __name__ == '__main__':
    main()
