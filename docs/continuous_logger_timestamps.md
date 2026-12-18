# 连续记录时间与 UWB 质量字段（schema v4）

默认记录路径为 `log/robot_domain_id_<ROS_DOMAIN_ID>/local_data_logger/local_XXX/run_XXXXXX/local_data_id_XXX.db`。
目录使用进程的 ROS 域 ID，未设置 `ROS_DOMAIN_ID` 时使用 `0`。批次编号持久递增，旧 `logger.db` 仍可读取。
命名、共享记录和汇总方式见[数据记录目录](data_recording_layout.md)。

回放时间轴为 UWB 设备帧内的 `system_time`（毫秒），不是 Linux 系统时间。
`uwb_frames.system_time` 和同次 UWB 回调写入的 `rtk_samples.uwb_system_time` 使用相同值。
数据库元数据 `time_base=node_frame2_system_time`、`system_time_source=device_frame`。

`local_time` / `uwb_local_time` 仅保留设备原始值供诊断，回放不使用它安排时间。
GPS 和里程计仍按 UWB 帧缓存采样，不改变原有采集频率、QoS 或配对策略。

- UWB 回调：`callback_unix_ns`、`callback_steady_ns`。
- GPS 缓存：`gps_timestamp_us`、`gps_timestamp_sample_us`、`gps_time_utc_us`、
  `gps_timestamp_time_relative_us` 及 GPS 回调系统/单调时间（纳秒）。
- 里程计缓存：`odom_stamp_sec`、`odom_stamp_nanosec` 及回调系统/单调时间（纳秒）。

主机时间采于 logger 回调入口、数据库锁之前，不代表串口收帧时刻。Unix 时间跨机比较要求同步；
单调时间只在同一主机/进程的时间域内比较。GPS UTC 为0时保留0，不伪造有效时间。
尚未收到GPS/里程计时，相应缓存字段为NULL。旧数据库不会自动迁移。

历史 `_Shift` 副本中的 system_time 是估计的合成时间，metadata 明确标记为
`synthetic_reciprocal_uwb_alignment_NOT_device_system_time`，不能与设备原始时间混为一谈。

## UWB 质量记录

schema v4 仅在现有表尾部新增字段，原有时间、里程计、RTK、距离字段含义不变：

| 表 | 新字段 | 来源 |
| --- | --- | --- |
| `uwb_frames` | `role` | 当前 UWB 设备的角色，原始整数值。 |
| `uwb_frames` | `voltage_v` | 当前 UWB 设备电压，单位伏。 |
| `uwb_frames` | `node_count` | 当前帧 `nodes` 的数量；没有邻居时保存 0。 |
| `uwb_distances` | `target_role` | 本条测距对端的设备角色。 |
| `uwb_distances` | `fp_rssi`、`rx_rssi` | 当前测距中由 nlink_parser 解码的两个 RSSI 原值。 |

每条质量记录通过原有 `uwb_frame_id` 关联所属帧及其 `system_time`，按方向保留，
不会把 A→B 与 B→A 的 RSSI 合并。电压和角色用于设备诊断，不直接代表测距精度。
记录器不对 RSSI 阈值、遮挡状态或测距可信度做推断，不新增过滤规则；
0 等特殊值按消息原样保存。

现有回调时间字段已可用于离线分析到达间隔和频率；不凭到达间隔直接判定丢包数，
因为当前消息没有帧序号。校验失败、尚未发布为 nodeframe2 的串口帧也不在记录范围内。

当前单机/多机回放和轨迹解析按列名查询原有字段，会忽略新增质量列，无需修改解算逻辑。
新回放程序仍可读取原先支持的旧数据库。旧数据库不会自动补写质量数据。
使用 `SELECT *` 后按固定列数解包、或严格限制 schema_version 的外部程序需要自行适配。
