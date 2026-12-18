# 透传与 RobotOdomDist 的时间字段

`data_trans` 使用 UWB 帧内的 `system_time` 作为跨机器人时间基准。
这里的设备时间不是 Linux Unix 时间，设备之间处于共同时间域仍是使用前提。

| 消息字段 | 来源与单位 |
| --- | --- |
| `LinktrackNodeDtInfo.system_time` | 发送端 `nodeframe2.system_time`，`uint32` 毫秒。完全替代原 `local_time` 字段。 |
| 本机 `RobotOdomDist.system_time` | 本机 UWB `system_time`，原生 `uint32` 毫秒，直接赋值。 |
| 远端 `RobotOdomDist.system_time` | 透传携带的发送端 UWB 时间，原生 `uint32` 毫秒，直接赋值。 |
| 本机 `RobotOdomDist.local_time` | 发布回调入口的本机 Linux Unix 时间，`builtin_interfaces/Time`（秒和纳秒）。 |
| 远端 `RobotOdomDist.local_time` | 接收 nodeframe0 回调入口的接收机 Linux Unix 时间，`builtin_interfaces/Time`。同帧内多个远端消息共享此时间。 |

UWB 时间 `12345 ms` 直接对应 `system_time=12345`，保留设备的 uint32 回绕行为。
Linux 时间直接通过 `rclcpp::Clock(RCL_SYSTEM_TIME).now()` 获取，不受 ROS `use_sim_time` 影响。
Linux 时间用于本机接收/发布诊断和帧龄检查。跨机数据对齐沿用设备的 `system_time`。

## 本机发送只取最新 UWB 帧

`Data_Trans` 的 `NodeFrame2` 订阅使用 Best Effort、KeepLast(1)。缓存随 UWB 输入更新，
每 200 ms 尝试用最新帧和最近的里程计组包。透传包和本机 `RobotOdomDist` 一起跳过过期帧
或与上一条已发消息有相同 `id` 和 `system_time` 的帧。新鲜帧的测距列表可以为空，
仍照常发送里程计。接收远端 `NodeFrame0` 的回调独立处理。

`frame2_max_age_ms` 默认 150，可通过 `nlink_dt_launch.py` 或 `robot_launch.py` 的同名参数设置。
帧龄把 RMW 同机发布至接收回调的时间和帧在缓存中等待的单调时钟时间相加。
RMW 源时间戳缺失、晚于本机回调时间或帧过期时，跳过该帧。解析器与 `Data_Trans` 应运行在同一主机。

所有收发端需重新编译并同步部署。此前透传消息将 `local_time` 字段更名为 `system_time`
时，这两个字段的 CDR 数据布局相同，但时间语义不同；不能从字节内容辨别。
`RobotOdomDist.system_time` 使用 uint32，`local_time` 使用 `builtin_interfaces/Time`。
本次新增 RSSI 会改变嵌套距离数组以及外层消息的 CDR 数据布局，新旧版本不能混用，
相关发布者、订阅者及序列化节点都需要重新编译。

连续记录 `continuous_logger` 仍直接保存原始 nodeframe2 的两个时间字段；
它的数据库 `local_time` 仍是 UWB 原始本地时间，详见
[连续记录时间字段](continuous_logger_timestamps.md)。多机回放继续读取各机数据库的
`system_time`。本次变更不增加实时解算的缓存、时间配对或插值功能。

## 测距 RSSI 透传

`nlink_interfaces/RobotDistance` 和 `robot_interfaces/RobotDistance` 均包含
`id`、`dis`、`fp_rssi`、`rx_rssi`。两个 RSSI 为 UWB 驱动解码后的浮点数，按设备协议
标注单位为 dB；不再缩放，不推断 LOS/NLOS，不做过滤。0 等特殊值按来源原样传递。

- 发送：从同一个 NodeFrame2 的每个 `nodes` 元素复制距离、目标 ID 和两个 RSSI，
  同时填入透传载荷与本机 `RobotOdomDist`。
- 接收：从透传载荷恢复每条距离的两个 RSSI，发布远端 `RobotOdomDist`。
- 含义：外层 `id=A`、距离元素 `id=B` 的 RSSI 是 A 接收 B 的测距信号时的观测，
  后续由 C 接收该载荷时含义不变；它不是 C 接收本次透传包时的信号强度。
- 空载荷或反序列化异常会记录告警并跳过该节点，继续处理同帧其他节点。
  该异常保护不提供旧版载荷兼容，也不能识别所有格式或版本错误。

本机连续数据库（旧名 `logger.db`、新名 `local_data_id_XXX.db`）的表结构和 RSSI 写入逻辑保持现状，
它已经直接记录 NodeFrame2 的 RSSI。目录与文件命名见[数据记录目录](data_recording_layout.md)。
旧 OdomDist 数据库记录器、处理器、读取器及回放程序保持现状，继续使用已有距离字段；
这次没有给它们新增 RSSI 持久化或质量处理。

在已构建工作空间中，可重新编译接口及其相关节点：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon build --packages-select nlink_interfaces robot_interfaces nlink_parser data_trans \
  data_logger relative_localization robot_front_end swarm_robot_bringup
source install/local_setup.bash
colcon test --packages-select data_trans --ctest-args -R '^nlink_dt_timestamps$' --output-on-failure
colcon test-result --test-result-base build/data_trans --verbose
```

桥接测试覆盖本机与远端路径、多个非连续目标 ID、空距离数组、RSSI 原值、UWB 时间边界、
位姿和 Linux 接收时间，以及空/截断载荷后的继续接收。实际 UWB 无线传输需实机验证。
