# Swarm_Turtles 小车采集端

每台小车运行三个串口驱动和一个本机打包节点 [turtle_observation](src/applications/turtle_observation/src/turtle_observation_node.cpp)。五台车通过 Wi-Fi 连接到 Swarm_Turtles_Master。
本端只采集与发布，SQLite 记录、二维协同定位和轨迹窗口都在 Master。总启动不启用 CAN、电机、底盘、飞控 Agent、UWB 数传或本地解算。

## 安装和启动

使用 Ubuntu 22.04、ROS 2 Humble、colcon、Eigen3 和提供 CMake 配置的 serial 库（本服务器位于 /usr/local/share/serial/cmake）。
仓库已带 MAVLink 头文件、px4_msgs、nlink_interfaces、robot_interfaces。运行用户需要串口权限。
仅同步源码，避免跨机器复制 build、install、log。边缘端和 Master 的包名有重叠，同机测试请使用两个独立终端，分别加载工作区。

```bash
cd ~/Swarm_Turtles
source /opt/ros/humble/setup.bash
bash scripts/build.sh
source install/setup.bash
export ROS_LOCALHOST_ONLY=0
ros2 launch swarm_robot_bringup robot_launch.py
```

编译脚本只构建采集链及其依赖。后续启动也可执行 `bash scripts/start_swarm_robot.sh`，二选一即可。
五台车均从各自的 ~/.bashrc 加载 ROS_DOMAIN_ID。命令行参数 domain_id 可覆盖环境变量，均未设置时默认使用 1 号车的域 129。

| 小车 UWB ID | 1 | 2 | 3 | 4 | 5 |
| --- | --- | --- | --- | --- | --- |
| ROS_DOMAIN_ID | 129 | 72 | 49 | 180 | 6 |

每台车设置自己的域。UWB ID 由硬件上报，修改域参数不会改变 UWB ID。
部署时在 Master 的 src/applications/swarm_robot_bringup/config/fleet.yaml 中按相同顺序修改 source_domains 和 robot_ids。
同一 Wi-Fi 下应允许设备互访和 DDS 发现，两端关闭 ROS_LOCALHOST_ONLY。每个源域只运行一套采集节点。

## 用 scp 分发源码

在服务器运行下列命令，替换为实际登录名和地址。可一次填写一台或多台小车，也可使用 SSH 别名。自定义 SSH 端口时在主机列表前加 `-P 2222`。

```bash
bash ~/Swarm_Turtles/scripts/scp_source.sh user1@192.168.31.129 user2@192.168.31.72
```

脚本把当前的 src、scripts、docs 和 README.md 复制到每个远端用户的 `~/Swarm_Turtles`，包含未提交的新源码。跳过 build、install、log、Git 元数据和 Python 缓存。远端同名文件会被覆盖，其他文件保留。任一目标失败会继续尝试其余小车，最后返回非零状态。

复制完成后在每台小车上执行 `cd ~/Swarm_Turtles && bash scripts/build.sh`，在已加载 ROS 2 环境的终端中编译。脚本不会修改小车的 `.bashrc` 或 ROS_DOMAIN_ID。

## 接线和时钟

| 输入 | 默认串口 | 波特率 | 本机话题 | 串口覆盖参数 |
| --- | --- | ---: | --- | --- |
| LinkTrack UWB | /dev/ttyCH343USB3 | 921600 | /nlink_linktrack_nodeframe2 | uwb_port |
| MicoVIO | /dev/ttyCH343USB1 | 921600 | /Odometry | vio_port |
| UM982 RTK | /dev/ttyCH343USB0 | 115200 | /fmu/out/vehicle_gps_position | rtk_port |

- MicoVIO 使用 [串口驱动](src/drivers/micovio_driver/README.md) 转换后的 nav_msgs/Odometry，子坐标系为 base_link，遵循 ROS 前、左、上。设备还发布 PX4 格式供调试。未使用无人机 LIO。
- 每个新的 NodeFrame2 触发一条 [TurtleObservation](src/interfaces/robot_interfaces/msg/TurtleObservation.msg)。仅含本机状态与本机测得的距离、两种 RSSI。无对端时仍发包。没有 UWB 帧就没有统一时间，停止发包。
- system_time 为原始 UWB System_Time 毫秒值，可从 uint32 最大值回绕到 0。包内 odom.header.stamp 由同一毫秒值拆分，原驱动话题的时间戳保留原义。不要按 Unix 时间解析。跨车解算要求各设备处于同一个 UWB 同步网络。
- 打包采用最近一帧，非硬件同步触发。odom_age_ms 按 MicoVIO 驱动接收时刻计算，rtk_age_ms 按 RTK 驱动收到 GGA 的单调时钟计算。默认分别超过 100、300 ms 时 has_odom、has_rtk 置假，对应年龄为 -1。可覆盖 odom_max_age_ms、rtk_max_age_ms。
- has_rtk 只表示收到新鲜帧。rtk_fixed 为真才有可用固定解经纬度，航向按弧度存储并单独检查是否有限。室内 fix_type=0、heading=NaN 可以正常记录。双天线安装角可用 heading_offset_deg 覆盖。

## 验收

另开一终端检查 1 号车，其他车相应改域。

```bash
cd ~/Swarm_Turtles
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=129
ros2 topic echo /turtle/observation --once
ros2 topic hz /turtle/observation
```

检查 domain_id、id、system_time 递增、has_odom 以及传感器年龄。没有包时先检查 NodeFrame2。
多台 UWB 上电后，检查 distances 是否包含正确的对端和正距离。各驱动也可单独启动，避免与总启动争用串口。

```bash
ros2 launch nlink_parser nlink_parser_launch.py
ros2 launch micovio_driver micovio.launch.py
ros2 launch rtk_driver rtk.launch.py
```

无需硬件的相关测试可在编译后运行。

```bash
ROS_LOCALHOST_ONLY=1 colcon test --packages-select micovio_driver turtle_observation \
  --return-code-on-test-failure --ctest-args -R '^(decoder_test|turtle_observation)$'
```

仓库保留原有分布式实验代码和历史文档用于对照。小车以 [robot_launch.py](src/applications/swarm_robot_bringup/launch/robot_launch.py) 为入口。
