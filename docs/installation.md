# 安装指南

本文介绍 Swarm Drones 的环境准备、设备配置与工作空间编译。项目功能、软件架构和运行方式见 [项目说明](../README.md)。以下命令以工作空间位于 `~/Swarm_Drones` 为例，请按实际路径调整。

## 1. 基础环境

项目使用 **Ubuntu 22.04 + ROS 2 Humble**。先完成 [ROS 2 Humble 安装](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)，再安装构建工具和本项目使用的基础库：

```bash
sudo apt update
sudo apt install build-essential cmake git pkg-config \
  python3-colcon-common-extensions python3-rosdep python3-dev \
  libeigen3-dev libpcl-dev libgoogle-glog-dev libsqlite3-dev \
  qtbase5-dev libapr1-dev \
  ros-humble-pcl-ros ros-humble-pcl-conversions
source /opt/ros/humble/setup.bash
```

Qt5 用于数据管理与轨迹回放界面，SQLite3 用于实验数据存储。运行图形界面需要可用的桌面显示环境；WSL 的配置见 [WSL 使用说明](wsl.md)。

## 2. 安装硬件驱动与通信依赖

按使用的硬件完成以下配置：

| 组件 | 安装说明 | 用途 |
| --- | --- | --- |
| USB 串口与 serial 库 | [Linux 串口驱动安装指南](https://github.com/VictorEastwood/Dev_Notes/blob/main/Linux/serial/Linux_Serial_Driver_Installation.md) | UWB 串口通信，以及 `nlink_parser` 的 `serial` 编译依赖 |
| Livox SDK2 与雷达驱动环境 | [Livox Driver2 安装指南](https://github.com/VictorEastwood/Dev_Notes/blob/main/Linux/livox/Linux_Livox_Driver2_Installation.md) | MID360 点云和 IMU 数据接入 |
| PX4 与 Micro XRCE-DDS Agent | [PX4 安装指南](https://github.com/VictorEastwood/Dev_Notes/blob/main/Linux/px4/Linux_PX4_Installation.md) | 飞控通信、RTK 数据接入和 PX4 仿真，按需安装 |

仓库已经包含 `livox_ros_driver2`、`px4_msgs` 和 `px4_ros_com`，无需向本工作空间重复添加同名 ROS 包。Livox SDK2 和 serial 属于外部依赖，需要先安装；`nlink_parser` 通过 CMake 的 `find_package(serial)` 查找 serial 库。

串口用户权限可通过以下命令配置，重新登录后生效：

```bash
sudo usermod -aG dialout "$USER"
```

设备接入后查看实际串口名称：

```bash
ls /dev/ttyUSB* /dev/ttyACM* /dev/ttyCH* 2>/dev/null
```

不同驱动生成的设备名称可能不同，后续启动参数应使用本机实际设备路径。

## 3. 配置设备参数

### MID360 网络与外参

修改 [MID360 网络配置](../src/drivers/livox_ros_driver2/config/MID360_config.json)，使主机网卡、雷达 IP 和数据接收地址一致。仓库当前配置的主机地址为 `192.168.1.5`，雷达地址为 `192.168.1.3`，部署时应按实际设备调整。

检查 [FAST-LIO MID360 配置](../src/algorithms/fast_lio/config/mid360.yaml) 中的输入话题、IMU 与雷达外参、机体安装旋转。当前配置包含绕 Y 轴 30° 的机体安装补偿，需要与实际安装姿态匹配。

### UWB 串口

[nlink_parser 启动文件](../src/drivers/nlink_parser/launch/nlink_parser_launch.py) 当前使用 `/dev/ttyCH343USB3`、`921600` 波特率。也可以直接启动节点并覆盖参数：

```bash
ros2 run nlink_parser nlink_parser_node --ros-args \
  -p port_name:=/dev/ttyCH343USB3 -p baud_rate:=921600
```

多机实验中，各 UWB 设备应使用不同的节点 ID，并配置为相互可测距、可通信的工作模式。

### CAN 与底盘（按需）

总启动文件目前保留了电机驱动和底盘的启动定义，默认不启动这两个节点。
[电机配置](../src/drivers/damiao_motor_driver/config/motors.yaml) 决定每条总线的接口模式、
波特率和电机所属通道。[底盘配置](../src/applications/chassis_control/config/mecanum.yaml)
中的 CAN ID 与方向需要匹配实际轮序。请先确认系统能识别所有 SocketCAN 接口。

```bash
cd ~/Swarm_Drones
export DAMIAO_CONFIG_FILE="$PWD/src/drivers/damiao_motor_driver/config/motors.yaml"
bash scripts/init_can.sh --dry-run
# 确认电机已失能、总线空闲后再初始化
bash scripts/init_can.sh
bash scripts/init_can.sh --check
```

编译并加载环境后，在设置了同一环境变量的终端运行
`ros2 launch damiao_motor_driver damiao_motor.launch.py`。详见[多通道配置和故障处理](../src/drivers/damiao_motor_driver/README.md)。
仅定位与采集时可跳过 CAN 初始化。

## 4. 编译工作空间

在工作空间根目录执行。首次使用 rosdep 时先初始化；已经初始化的系统跳过 `sudo rosdep init`：

```bash
source /opt/ros/humble/setup.bash
sudo rosdep init
rosdep update
cd ~/Swarm_Drones
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y --skip-keys serial
colcon build --symlink-install
source install/setup.bash
```

这里跳过的 `serial` 必须已按第 2 节安装。若 rosdep 报告其他依赖缺失，应先解决对应错误再编译。完整工作空间还包含仿真包，rosdep 会根据包声明安装相应依赖。

内存较小的设备可以用以下命令替代默认构建命令：

```bash
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential
```

修改配置文件后，如安装目录中的文件没有同步更新，重新编译对应包再启动。

## 5. 检查安装结果

```bash
source /opt/ros/humble/setup.bash
cd ~/Swarm_Drones
source install/setup.bash
ros2 pkg prefix swarm_robot_bringup
ros2 pkg prefix fast_lio
ros2 pkg prefix robot_front_end
```

命令应返回本工作空间内的安装路径。后续每个新终端都需要加载 ROS 2 和工作空间环境，具体运行顺序见 [README 启动说明](../README.md#启动命令)。

| 现象 | 检查内容 |
| --- | --- |
| 找不到 `serial` | 确认已安装提供 CMake 配置的 serial 库；必要时设置其安装前缀到 `CMAKE_PREFIX_PATH` |
| 找不到 Livox SDK 库 | 确认 Livox SDK2 已安装，检查 `/usr/local/lib`，安装后执行 `sudo ldconfig` |
| 串口无法打开 | 检查设备路径、`dialout` 用户组及是否有其他进程占用串口 |
| 无雷达数据 | 检查网卡地址、雷达地址和 MID360 配置中的主机接收地址 |
| Qt 窗口无法打开 | 检查桌面会话、`DISPLAY` 或 WSL 图形环境 |
