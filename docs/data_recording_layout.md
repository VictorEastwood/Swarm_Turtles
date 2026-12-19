> 本文保留原无人机实验的记录格式。小车仅采集数据，记录和解算由 Swarm_Turtles_Master 完成。当前启动步骤见[小车说明](../README.md)。

# 本机数据、共享消息与本地回放数据集

本机连续记录和在线相对定位默认写入 `log/robot_domain_id_<ROS_DOMAIN_ID>/`，其中域 ID 取自进程实际使用的 ROS 域。未设置 `ROS_DOMAIN_ID` 时使用 `0`。相对路径以进程工作目录为准。

```text
log/
├── robot_domain_id_51/
│   ├── local_data_logger/
│   │   └── local_001/
│   │       └── run_000001/
│   │           ├── run.json
│   │           └── local_data_id_001.db
│   └── relative_localization/
│       └── receiver_001/
│           ├── current -> run_000001/
│           └── run_000001/
│               ├── run.json
│               ├── odom_dist_id_001.db
│               ├── odom_dist_id_002.db
│               ├── odom_dist_id_007.db
│               └── localization_attempts.jsonl
└── local_data_datasets/
    └── dataset_000001/
        ├── dataset.json
        ├── local_data_id_001.db
        ├── local_data_id_002.db
        └── local_data_id_007.db
```

如需继续使用已有目录，可用非空的 `output_root` 或 `storage_root` 指向原路径。显式指定的路径直接作为相应根目录，已有数据无需迁移。

每个 `local_XXX`、`receiver_XXX` 内独立递增 `run_XXXXXX`。汇总工具在 `log/local_data_datasets` 下独立递增 `dataset_XXXXXX`。
`.run_index` 保存分配过的最大编号，`.run_index.lock` 用于进程间互斥，创建时同时检查已有编号目录。
删除某个批次但保留索引不会复用编号；中断可能留下空目录或跳号，不覆盖已有目录。
索引损坏会报错，不静默归零。清空根目录及索引后无法保证跨清理递增，随机 UUID 仍用于区分归档。
同号批次不表示同一次实验，不能只根据编号或 UWB 时间区间重叠自动匹配不同机器的记录。

## 本机连续记录

```bash
ros2 launch data_logger continuous_logger.launch.py
# Point-LIO 的使用方式：
ros2 launch data_logger continuous_logger.launch.py odometry_topic:=/aft_mapped_to_init
```

保留 `continuous_logger_node` 启动入口。收到第一条本机 NodeFrame2 后获取实际 ID，分配该 ID 的批次目录，
创建数据库并记录这第一帧。ID 0 有效；收到之前只缓存最新里程计和 RTK，不创建假 ID 数据库。
中途收到不同 ID 的帧会告警并拒绝该帧，切换本机 ID 需重启记录器。

数据库表结构仍是 schema v4，采样、时间含义及原有字段保持现状，见
[连续记录时间字段](continuous_logger_timestamps.md)。`run.json` 保存类型、本机 ID、编号、UUID、文件名和状态。

## OdomDist 连续记录

```bash
ros2 launch data_logger odom_dist_continuous_logger.launch.py
# 独立接收机可显式指定身份，无需等待本机 UWB 帧：
ros2 launch data_logger odom_dist_continuous_logger.launch.py receiver_id:=1
```

默认 `receiver_id=-1`，通过本机 NodeFrame2 获取接收机身份，绝不拿第一条远端 OdomDist 的 ID 猜测接收机身份。
收到身份之前使用相同的有界队列缓存；退出时若仍无身份，会告警并放弃该队列，不能落入虚假接收机目录。
每个源 ID 第一次出现时新建对应数据库，支持非连续 ID 和动态加入；暂时断连后继续写同批次同源数据库。
节点重启创建新批次。

参数默认值：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `output_root` | `log/robot_domain_id_<ROS_DOMAIN_ID>/relative_localization` | 独立记录 launch 的接收记录根目录 |
| `odom_dist_topic` | `robot_odom_dist` | 本机和远端共享消息 |
| `node_frame2_topic` | `nlink_linktrack_nodeframe2` | 本机接收机身份来源 |
| `queue_capacity` | 1000 | 待写消息最大数量，不含 DDS 接收队列 |
| `commit_period_ms` | 50 | 后台提交周期 |
| `commit_interval` | 100 | 达到此待提交消息数量时提前提交 |

回调只入队；一个后台线程独占全部写连接，使用预编译语句、WAL 和批量事务。队列满时丢弃最旧待写消息，
保留最新消息。首次溢出会告警，累计丢弃数量写入 `run.json`。正常退出排空队列并提交。
写入失败时记录失败状态并退出，未提交事务回滚。

新接收库采用独立 schema v1，与本机记录和旧服务式记录库不同：

- `metadata`：类型、源 ID、接收机 ID、批次 UUID、时间和载荷含义、已提交接收序号。
- `messages`：源 ID、原始 `system_time`、原始 `local_time`、接收序号、记录回调 Unix/单调时间、位姿，
  以及完整 `RobotOdomDist` 的 ROS 2 CDR 字节。完整载荷保留里程计头、速度和协方差等字段；
  远端消息未提供的字段仍是消息原值，不能当成真实测量。
- `distances`：关联消息、目标 ID、距离、`fp_rssi`、`rx_rssi`。

按 `system_time,id` 和 `message_id,target_id` 建索引。重复时间戳、空距离数组和 RSSI 特殊值原样保留。
NaN 在 SQLite 结构化浮点列中保存为 NULL，完整 CDR 载荷保留原始值。
`metadata.last_committed_receive_seq` 与对应数据在同一事务提交。记录器首次提交后原子更新 `current` 链接。

## 在线相对定位

整机启动文件负责同时启动 OdomDist 记录器和在线定位。默认算法为三维 `v2_huber_graph_3d`，估计 XYZ 平移、相对航向和链路的常值测距偏差。
也可选择三维 `v1_huber_graph_3d`，或二维 `basic_ls_v1`、`two_stage_gnc_v1`、`huber_tree_v2`、`huber_bias_v3`。 算法说明见原 Swarm_Drones 工程

```bash
ros2 launch swarm_robot_bringup robot_launch.py relative_localization_algorithm:=huber_tree_v2
```

这个启动参数对本次启动生效。需要修改整机启动的长期默认值时，编辑
`src/applications/swarm_robot_bringup/launch/robot_launch.py` 中
`relative_localization_algorithm` 的 `default_value` 并重新构建 `swarm_robot_bringup`。

记录器已独立启动时，可以在同一 ROS 域和命名空间启动定位：

```bash
ros2 launch relative_localization online_relative_localization.launch.py algorithm:=huber_tree_v2
```

记录器在 `localization_input` 发布实验身份和原始观测，按 `run_uuid` 区分实验。
定位直接消费这个实时流。记录线程独立提交 SQLite。记录器退出或开始下一个 run 时，旧解结束。
定位进程中途启动时从加入后的实时数据开始积累。

`initial_relative_transforms` 发布对端 odom 坐标系到本机 odom 坐标系的固定变换。
`current_relative_poses` 发布同一 UWB 时刻对端机体在本机机体坐标系下的位姿。状态值为
0（等待对齐）、1（有效）和 2（数据过期）。启动配置默认积累 60 秒有效历史后尝试首解，
每隔至少 120 秒尝试复算，每对最多采用 500 个均匀样本。当前位姿默认以 20 Hz 发布。

记录器在 run 内保存 `localization_attempts.jsonl`。每行包含算法、参数、求解截止时间、
按来源的观测进度、各机器人对的样本数量和误差以及有效变换。`solution_id` 与输出关联。

`receive_seq` 是记录器的接收顺序。`receive_steady_ns` 用于重放到达间隔，跨机对齐使用
UWB `system_time`。在线接收和 SQLite 写入各自排队，过载时核对 `run.json` 的丢弃计数
和求解诊断中的输入进度。旧界面的单次采集、处理和求解服务仍可独立启动。

## 用接收端归档模拟实时解算

选择含 `run.json` 的已关闭 OdomDist 批次，归档前将 SQLite 的 WAL 提交到主库。
默认以原速回放，`speed:=0.0` 取消墙钟等待。
回放通过同一定位核心按记录的接收间隔推进，结果默认写入
`log/relative_localization_replay/<run_uuid>/<algorithm>/<replay_id>/`。

```bash
ros2 launch relative_localization replay_relative_localization.launch.py \
  run_dir:=/path/to/receiver_001/run_000001 algorithm:=basic_ls_v1 speed:=0.0

ros2 launch relative_localization replay_relative_localization.launch.py \
  run_dir:=/path/to/receiver_001/run_000001 algorithm:=huber_tree_v2 speed:=0.0
```

回放输出求解诊断 `localization_attempts.jsonl` 和相对位姿 `current_relative_poses.csv`。
CSV 的 `arrival_ns` 相对记录开始，`system_time_ms` 是展开后的 UWB 时间。三维模式追加 `z,qx,qy,qz,qw`。
指定 `result_dir` 时使用输入批次外的一个新目录。对比时用同一批次和配置，
按诊断中的截止时间和接收序号对齐结果。RTK 可另行用于误差评估。

## 汇总同一次实验的本机数据

明确选择每台机器本次实验对应的一个文件或一个 run 目录，至少两台；编号可以不同：

```bash
ros2 run data_logger collect_local_dataset \
  --output-root log/local_data_datasets --note "same experiment, selected manually" \
  /data/local_001/run_000003 \
  /data/local_002/run_000017 \
  /data/local_007/run_000008
```

工具使用 SQLite 在线备份接口从一致的已提交快照生成完整副本，包含仍在 WAL 中的已提交数据；不会修改源库。
每个源库的快照独立取得，不保证多个正在增长的库取到同一截止时刻。需要固定整次实验时建议记录结束后汇总。
输入也可为旧 `logger.db`。检查单一源 ID、文件名匹配、ID 唯一、里程计/RTK 最小样本数以及共同 UWB 时间区间。
时间区间不能证明同次实验，选择对应批次由使用者负责。
清单中的共同区间是 UWB 帧时间范围的交集；实际回放还会按有效里程计和 RTK 数据进一步限制时间范围。

`dataset.json` 记录来源路径、run UUID/编号（若有）、样本数、时间范围及备注。构建状态先为 `building`，
成功后原子改为 `ready`，失败标记 `failed`；回放拒绝未完成数据集。失败目录保留用于检查，不覆盖重试。

## 本地多机回放

```bash
ros2 run robot_front_end multi_trajectory_playback_node log/local_data_datasets/dataset_000001
```

支持 manifest 指定的新数据集、当前层平铺 `local_data_id_XXX.db`，以及旧的每机子目录 `logger.db`。
没有 manifest 时只查看当前层和一层子目录，不递归扫描全部历史批次。以库内 ID 为准并校验新文件名，重复 ID 报错。
单机回放仍可直接选择本机 `.db`。OdomDist 接收库不作为多机回放输入；定位算法和 `system_time` 配对逻辑保持现状。

测试入口：

```bash
colcon test --packages-select data_logger --ctest-args -R '^(recording_storage_test|recording_nodes)$' --output-on-failure
colcon test --packages-select robot_front_end --ctest-args -R '^multi_trajectory_core_test$' --output-on-failure
```
