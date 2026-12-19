# MicoVIO 串口驱动（C++ / ROS 2 Humble）

独立读取 MicoVIO 的 MAVLink UART，保留 `px4_msgs/msg/VehicleOdometry`，同时转发 `nav_msgs/msg/Odometry`。
不依赖飞控、Micro XRCE-DDS Agent、MAVROS、MAVSDK 或 Python 运行节点。
Python 仅用于 ROS 2 launch。

## 目录与依赖

```text
src/libraries/mavlink_headers/       官方 MAVLink 2 头文件与 ament 安装封装
src/drivers/micovio_driver/
  include/micovio_driver/           流式解析器、串口接口
  src/decoder.cpp                   MAVLink 解包和 VehicleOdometry 映射
  src/serial_port.cpp               Linux termios 串口配置
  src/micovio_driver_node.cpp       独立读取线程、重连、ROS 发布
  launch/micovio.launch.py
  config/micovio.yaml
  test/decoder_test.cpp              分帧、粘包、CRC、转换及伪串口测试
```

必需：GCC/C++17、CMake、colcon、ROS 2 Humble 的 `ament_cmake` / `rclcpp`，
`nav_msgs`、Eigen3、仓库已有的 `px4_msgs` 和新增的 `mavlink_headers`。
串口使用 Linux 系统 API，无需安装或编译第三方 serial 库。
MAVLink 官方头文件已经随项目放在 libraries 中，不需要单独编译或联网获取。
测试额外依赖 `ament_cmake_gtest`（本机已安装）。

## 1. 检查环境

```bash
cd ~/Swarm_Turtles
source /opt/ros/humble/setup.bash
colcon list --names-only
ls -l /dev/ttyCH343USB1
```

列表应包含 `mavlink_headers`、`px4_msgs`、`micovio_driver`。
如果在其他机器缺少构建工具或测试包，可以安装：

```bash
sudo apt install build-essential cmake python3-colcon-common-extensions ros-humble-ament-cmake-gtest
```

## 2. 编译

```bash
cd ~/Swarm_Turtles
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select mavlink_headers micovio_driver
source install/setup.bash
ros2 pkg executables micovio_driver
```

以上复用工作空间已安装的 `px4_msgs`，只编译新增的库包和驱动包。
应看到 `micovio_driver micovio_driver_node`。修改源码后重复构建并重新 source。

如果是全新工作空间，尚未构建过 `px4_msgs`，改用
`colcon build --packages-up-to micovio_driver`，会先编译依赖。
不要在已有普通安装的 px4_msgs 构建目录上直接切换 `--symlink-install`，
否则 ament Python 生成目录可能与软链接冲突；无需删除旧目录，复用已安装消息包即可。

## 3. 接线与串口权限

模组供电为 5 V，UART 信号电平为 3.3 V LVTTL。
模组 TX 接串口适配器 RX，模组 RX 接适配器 TX，共地。
按厂家接口图确认具体针脚，不能使用 RS-232 电平。

串口默认 `/dev/ttyCH343USB1`，921600 波特率、8N1、无软硬件流控。
如果用户无串口访问权限：

```bash
sudo usermod -aG dialout "$USER"
```

重新登录后生效。关闭占用该端口的助手/串口工具。驱动请求独占打开串口。
模组上电至开始输出可能需要约 12 秒，并按厂家要求下视安装、具备合适的地面纹理。

## 4. 启动

```bash
cd ~/Swarm_Turtles
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch micovio_driver micovio.launch.py
```

PX4 格式默认发布到 `/fmu/out/vehicle_odometry`，保持现有订阅名称。
同一 ROS 域中不要同时让 PX4 Agent 和此驱动向同一话题发布两套里程计。
若要同时对比，可以覆盖话题：

```bash
ros2 launch micovio_driver micovio.launch.py port:=/dev/ttyCH343USB1 topic:=/micovio/vehicle_odometry
```

或不使用 launch，直接运行 C++ 节点：

```bash
ros2 run micovio_driver micovio_driver_node --ros-args -p port:=/dev/ttyCH343USB1 -p baud_rate:=921600
```

`system_id` 和 `component_id` 参数可筛选 MAVLink 来源，默认 -1 接收所有来源。
可通过直接运行节点的 `-p system_id:=... -p component_id:=...` 设置。
启动时打开失败、断线后每秒重试，不需要重启节点。

## 5. 验证

另开终端加载 ROS 2 和工作空间环境后：

```bash
ros2 topic echo /Odometry --once
ros2 topic type /fmu/out/vehicle_odometry
ros2 topic info /fmu/out/vehicle_odometry --verbose
ros2 topic echo /fmu/out/vehicle_odometry --qos-reliability best_effort --once
ros2 topic hz /fmu/out/vehicle_odometry
```

`/fmu/out/vehicle_odometry` 消息类型应为 `px4_msgs/msg/VehicleOdometry`。发布 QoS 为 SensorDataQoS
（best effort、volatile、depth 5），订阅端应使用兼容 QoS。
`hz` 持续运行，Ctrl+C 结束。

驱动每 5 秒打印累计字节数、合法帧数、CRC/签名错误数及里程计发布数。
首次收到里程计会打印源 ID、原始 MAVLink 坐标系和设备时间戳。
字节增长但没有合法帧：核对波特率、接线、协议。
合法帧增长但无里程计：核对是否收到消息 331、来源 ID 筛选及初始化状态。

## 6. 收包与字段语义

- 单独线程 `poll` 等待，4096 字节缓冲反复 `read` 至暂时无数据。
  一次读取可以包含半帧、一帧或多帧，绝不假设 `read` 对应整帧。
- 每个解析器持有独立 MAVLink 缓冲和状态。普通超时、短读和 EAGAIN
  不清空半帧；只有断线重连清空旧连接的解析状态。
- 官方 MAVLink 状态机完成长度、CRC 和帧解析；错误帧不发布。
  不使用 `tcflush` 清空接收数据。断线时不能恢复已经在物理链路丢失的字节。
- 主动输出的数据被动接收，不发送 HEARTBEAT、配置或控制命令。
  如果设备固件需要握手/请求输出，需要依据实机协议再增加。
- 消息 331 转换为 VehicleOdometry 和 ROS Odometry；其他合法 MAVLink 消息只计数，不另建话题。
- 参照 PX4 MAVLink receiver 映射 NED/ENU/LOCAL_FRD/LOCAL_FLU 位置和速度，
  BODY_FRD 速度保留机体系。未知坐标系/无效字段使用 UNKNOWN 或 NaN。
  相对任意航向的 FRD 不会被伪装成真北对齐 NED。
- 四元数顺序保持 w/x/y/z。与 PX4 receiver 相同，四元数和角速度直接复制；
  ENU/FLU 的姿态及姿态方差不能仅凭位置的轴变换推断正确，需实机核对。
  优先确认设备输出 LOCAL_NED 或 LOCAL_FRD。
- 从 21 元素上三角协方差提取对角元素，未知协方差保留 NaN。
  NAIVE 估计器不使用协方差。reset_counter 和 quality 保留。
- `timestamp`、`timestamp_sample` 均使用主机 steady_clock 的接收时刻（微秒）。
  没有把设备启动时间或 UNIX 时间冒充飞控时钟，也没有实现 TIMESYNC。
  因此它们不是同步后的真实采样时刻，不能据此直接做跨设备精确时间对齐。
  如后续需要对齐 UWB 或飞控时间，应再实现并验证独立的时钟同步方案。

此驱动统一消息类型和话题接口，输出的是设备 VIO 结果，不是 PX4 EKF 融合结果。

### 连续记录与数传

每收到一帧有效位姿，驱动就向 `/Odometry` 发布一条 `nav_msgs/msg/Odometry`。
没有新帧时不补发。该话题使用 reliable、volatile、depth 10，兼容连续记录和数传的默认订阅。
可用 `odometry_topic` 修改输出话题。不要让其他里程计同时发布到该话题。

- `header.stamp` 为接收时的 ROS 时间。位姿使用 `odom`，速度使用 `base_link`。
- 假设模组机体按前、右、下（FRD）定义且安装方向与底盘对齐。局部 FRD 转为前、左、上，NED 转为 ENU。按原始 MAVLink 坐标系转换姿态、速度及协方差。
- 位置或四元数无效、位姿坐标系未知、质量为 -1 时跳过 ROS 位姿。线速度参考系无法确定时线速度为 NaN。
- 记录器和数传仍沿用各自原有的缓存与采样逻辑。

## 7. 自动测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select micovio_driver --event-handlers console_direct+
colcon test-result --test-result-base build/micovio_driver/test_results --verbose
```

覆盖所有两段分割位置、逐字节输入、100 帧粘包、噪声、坏 CRC 后恢复、
多解析器状态隔离、字段映射、未知字段及 Linux 伪串口小块读取。
软件测试不能替代对真实设备频率、坐标系、时延、质量和重置行为的验证。

## 官方参考

- https://microair.com/zh/docs/sensors/visual-inertial-odometry-sensor/microvio
- https://mavlink.io/en/mavgen_c/
- https://mavlink.io/en/messages/common.html#ODOMETRY
- https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/mavlink/mavlink_receiver.cpp
