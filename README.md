# Swarm Drones：GNSS 拒止环境下的多机协同定位

Swarm Drones 是一个基于 ROS 2 的多机器人协同定位实验平台。项目使用激光雷达与 IMU 建立各机器人的本地里程计，结合机器人之间的 UWB 测距和里程计交换，估计不同本地坐标系之间的相对位置与航向关系，在不依赖 GNSS 定位输入的条件下重建机群轨迹。

仓库覆盖传感器接入、数据通信、实验记录、相对位姿求解和可视化，同时包含 PX4 无人机接口与麦克纳姆底盘控制模块。在线协同定位和实时显示支持三维，离线多机回放处理二维平面位置与航向。RTK 数据用于实验轨迹对齐与误差评估，多机回放中的定位算法只使用里程计和 UWB 测距。

[安装指南](docs/installation.md) · [多机协同定位回放](docs/multi_trajectory_playback.md) · [轨迹匹配说明](docs/trajectory_matching.md)

独立的 MicoVIO 串口接入见 [MicoVIO C++ 驱动](src/drivers/micovio_driver/README.md)：
官方 MAVLink 头文件放在 `src/libraries/mavlink_headers`，驱动放在
`src/drivers/micovio_driver`，仅发布 `px4_msgs/msg/VehicleOdometry`，不依赖飞控或 Agent。
默认串口 `/dev/ttyCH343USB0`，不改变现有总启动和 LIO 链路。

## 软件架构

```mermaid
flowchart TD
    L[Livox MID360 点云与 IMU] --> LD[livox_ros_driver2]
    LD --> F[fast_lio：本地里程计]
    U[UWB 测距与数传设备] <--> N[nlink_parser]
    F --> D[data_trans：里程计打包与多机数据汇总]
    N <--> D
    F --> C[continuous_logger：连续记录]
    N --> C
    P[PX4 / RTK 评估数据] --> C
    D --> O[OdomDist 记录与实验输入]
    O --> R[relative_localization：实时估计]
    O --> OD[(OdomDist 归档)]
    OD --> R
    R --> UI[robot_front_end：实时位姿与轨迹]
    C --> DB[(各机器人 logger.db)]
    DB --> M[robot_front_end：多机协同定位回放与评估]
```

| 层次 | 主要模块 | 职责 |
| --- | --- | --- |
| 设备接入 | `livox_ros_driver2`、`nlink_parser` | 发布雷达/IMU 数据，解析 UWB 测距与数传帧 |
| 本地定位 | `fast_lio`、`point_lio` | 激光惯性里程计，当前总启动文件使用 Point-LIO |
| 机间通信 | `data_trans` | 发送本机里程计，汇总里程计与测距为 `robot_odom_dist` |
| 数据管理 | `data_logger`、`ui_logger` | SQLite 数据记录、数据处理与监视 |
| 协同求解 | `relative_localization`、`robot_front_end` | 在线相对位姿、OdomDist 模拟实时回放及整段轨迹评估 |
| 平台控制 | `nav_drone_control`、`px4_ros_com`、`chassis_control`、`damiao_motor_driver` | PX4 通信与控制、CAN 电机和底盘控制 |
| 系统集成 | `swarm_robot_bringup` | 组织驱动、里程计、记录服务和底盘模块的启动 |
| 消息接口 | `robot_interfaces`、`nlink_interfaces`、`px4_msgs`、`damiao_motor_interfaces` | 自定义消息与服务定义 |

- **在线定位与模拟实时回放**使用 OdomDist 观测，默认使用三维 `v2_huber_graph_3d`，可通过参数选择三维 `v1_huber_graph_3d` 或二维 `basic_ls_v1`、`two_stage_gnc_v1`、`huber_tree_v2`、`huber_bias_v3`。 [定位算法说明](src/algorithms/relative_localization/README.md)
- **本机连续记录与整段轨迹回放**：每台机器人记录本机里程计、UWB 和可用的 RTK 数据，汇总各机 `logger.db` 后进行协同定位回放。支持 Basic Least Squares 与 Two-Stage GNC，加载完整数据后求解静态的本地到公共坐标系变换。

整机启动会运行 OdomDist 记录和在线定位。在线算法选择与 OdomDist 回放见 [数据记录与回放说明](docs/data_recording_layout.md#在线相对定位)。整段回放的同步、对齐和误差定义见 [多机回放说明](docs/multi_trajectory_playback.md)。

## 目录结构

```text
Swarm_Drones/
├── README.md
├── docs/                            # 安装、实验与回放说明
├── scripts/                         # 构建、设备初始化、仿真和数据分析脚本
│   ├── build.sh
│   ├── init_can.sh
│   ├── start_swarm_robot.sh
│   └── start_x500_lidar_sim.sh
└── src/
    ├── algorithms/
    │   ├── fast_lio/                # 默认激光惯性里程计
    │   ├── point_lio/               # 另一套激光惯性里程计实现
    │   └── relative_localization/   # 在线相对位姿求解与 OdomDist 回放
    ├── applications/
    │   ├── swarm_robot_bringup/     # 系统总启动入口
    │   ├── data_trans/              # UWB 数传与多机数据汇总
    │   ├── data_logger/             # 连续数据记录与数据集汇总
    │   ├── robot_front_end/         # 实时位姿与轨迹、单机及多机回放
    │   ├── ui_logger/               # 数据监视界面
    │   ├── chassis_control/         # 麦克纳姆底盘控制
    │   ├── nav_drone_control/       # PX4 无人机控制
    │   └── px4_ros_com/             # PX4 ROS 2 通信示例与工具
    ├── drivers/
    │   ├── livox_ros_driver2/       # Livox 雷达驱动
    │   ├── nlink_parser/            # UWB 协议解析与串口通信
    │   ├── damiao_motor_driver/     # 达妙电机 CAN 驱动
    │   ├── livox_custom_converter/  # 点云消息转换
    │   └── livox_gazebo_simulation/ # 雷达仿真模型与启动文件
    └── interfaces/
        ├── robot_interfaces/
        ├── nlink_interfaces/
        ├── px4_msgs/
        └── damiao_motor_interfaces/
```

编译后会生成 `build/`、`install/`、`log/`。本机连续记录和在线相对定位默认写入运行目录下的 `log/robot_domain_id_<ROS_DOMAIN_ID>/`，因此建议统一从工作空间根目录启动。未设置 `ROS_DOMAIN_ID` 时使用 `robot_domain_id_0`。详见[数据记录目录](docs/data_recording_layout.md)。

## 环境配置

使用 **Ubuntu 22.04 + ROS 2 Humble**，构建工具为 `colcon` / CMake。主要外部依赖包括 Livox SDK2、serial、Eigen3、PCL、Qt5 和 SQLite3；Point-LIO 还使用 glog。接入 PX4 或 RTK 数据时需要 Micro XRCE-DDS Agent。

按照 [安装指南](docs/installation.md) 安装依赖后编译：

```bash
source /opt/ros/humble/setup.bash
cd ~/Swarm_Drones
colcon build --symlink-install
source install/setup.bash
```

部署前需要核对的配置：

| 配置 | 当前值或作用 |
| --- | --- |
| [MID360 网络](src/drivers/livox_ros_driver2/config/MID360_config.json) | 主机 `192.168.1.5`，雷达 `192.168.1.3` |
| [FAST-LIO 参数](src/algorithms/fast_lio/config/mid360.yaml) | `/livox/lidar`、`/livox/imu`，包含机体安装旋转补偿 |
| [UWB 启动配置](src/drivers/nlink_parser/launch/nlink_parser_launch.py) | `/dev/ttyCH343USB3`，波特率 `921600` |
| [电机配置](src/drivers/damiao_motor_driver/config/motors.yaml) | CAN 接口、电机 ID 和电机参数 |
| [底盘配置](src/applications/chassis_control/config/mecanum.yaml) | 底盘参数与电机方向 |
| [完整启动脚本](scripts/start_swarm_robot.sh) | 工作空间固定为 `/home/shidong/Swarm_Drones`，Agent 串口为 `/dev/ttyCH343USB1` |

多台机器人必须使用不同的 UWB 节点 ID。当前定位链路有 `/Odometry` 等绝对话题名，总启动文件没有提供整套多机命名空间配置；若各机处于同一 ROS 域，需先规划话题隔离，避免本机记录器接收其他机器人的里程计。通过 UWB 交换数据的部署可以为各机设置不同的 `ROS_DOMAIN_ID`。

## 启动命令

以下示例假设工作空间位于 `~/Swarm_Drones`。每个终端都先执行：

```bash
source /opt/ros/humble/setup.bash
cd ~/Swarm_Drones
source install/setup.bash
```

### 1. 完整实验平台

当前总启动入口包含 UWB、MID360、Point-LIO、数传、本机及 OdomDist 连续记录和在线相对定位。

使用底盘时先按[电机驱动说明](src/drivers/damiao_motor_driver/README.md)初始化 CAN。总启动文件默认未启用电机和底盘节点。

```bash
export DAMIAO_CONFIG_FILE="$PWD/src/drivers/damiao_motor_driver/config/motors.yaml"
bash scripts/init_can.sh
```

若需要飞控或 RTK 数据，在独立终端启动 Agent，并按实际设备修改串口：

```bash
MicroXRCEAgent serial --dev /dev/ttyCH343USB1 -b 921600
```

启动平台：

```bash
ros2 launch swarm_robot_bringup robot_launch.py
```

也可以使用 `bash scripts/start_swarm_robot.sh` 完成 CAN 初始化、Agent 和总 launch 的启动，该脚本根据自身位置确定工作空间，使用前需确认串口与本机一致。该脚本与上述手动启动方式二选一。

### 2. 分模块启动定位与采集

仅需要传感器、里程计与数据采集时，按顺序在**不同终端**运行以下命令。此方式与完整平台启动二选一，避免重复启动相同节点。

UWB 驱动：

```bash
ros2 launch nlink_parser nlink_parser_launch.py
```

MID360 驱动：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

FAST-LIO，使用 MID360 配置：

```bash
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml rviz:=false
```

里程计数传与测距汇总：

```bash
ros2 launch data_trans nlink_dt_launch.py
```

连续记录：

```bash
ros2 launch data_logger continuous_logger.launch.py
```

可用 `output_root` 指定记录目录。记录器默认订阅 `/Odometry`、`nlink_linktrack_nodeframe2` 和 `/fmu/out/vehicle_gps_position`。RTK 评估数据需要另行接入 PX4 Agent；GNSS 拒止实验仍以里程计和 UWB 为定位输入。

### 3. 实时轨迹显示

各机运行里程计和在线定位后，可在显示端选择二维或三维前端。

```bash
ros2 launch robot_front_end live_global_trajectory.launch.py
ros2 launch robot_front_end live_global_trajectory_3d.launch.py
```

三维视图中，左键拖动旋转视角，右键或中键拖动平移视图，滚轮缩放，左键双击重置视角。「适应视图」保留当前角度并重新适应轨迹范围。全局原点、车辆状态、相对位姿和 UWB 对比沿用同一套订阅与界面。三维视图增加 Z 列，并用 XYZ 斜距与 UWB 测距比较。

两个入口都读取 [实时显示配置](src/applications/robot_front_end/config/live_global_trajectory.yaml)，可用 `config:=/path/to/config.yaml` 指定机器人 ID、源 ROS 域和话题。同时打开两个窗口时，为第二个窗口指定另一个显示域，例如 `display_domain:=31`。

### 4. 离线轨迹回放

单机轨迹回放：

```bash
ros2 launch robot_front_end trajectory_playback.launch.py
```

多机协同定位回放，启动后选择数据集目录：

```bash
ros2 launch robot_front_end multi_trajectory_playback.launch.py
```

也可以指定一个已有的数据集目录：

```bash
ros2 launch robot_front_end multi_trajectory_playback.launch.py dataset:=/path/to/dataset
```

数据集按机器人分别保存数据库，例如：

```text
dataset/
├── robot_1/logger.db
├── robot_2/logger.db
└── robot_3/logger.db
```

机器人编号以数据库中的 `robot_id` 为准。多机回放支持两台及以上机器人，要求 UWB 测距图连通。详细操作见 [多机协同定位回放](docs/multi_trajectory_playback.md)。

### 5. 检查数据链路

启动后在另一个已加载环境的终端检查：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /Odometry
ros2 topic echo /nlink_linktrack_nodeframe2 --once
ros2 topic echo /robot_odom_dist --once
ros2 topic list
```

`ros2 topic hz` 会持续运行，检查后按 `Ctrl+C` 再执行下一条命令。雷达和里程计应持续发布，UWB 帧应包含本机 ID 与测距信息。启动数传后应能收到 `robot_odom_dist`。使用完整平台时，话题列表中应出现 `/current_relative_poses`。
