# 多机协同定位回放

启动：

```bash
ros2 launch robot_front_end multi_trajectory_playback.launch.py
```

可在启动时直接指定目录：

```bash
ros2 launch robot_front_end multi_trajectory_playback.launch.py dataset:=log/2026_10_8_Shift
```

也可直接给可执行程序传入数据集目录：

```bash
ros2 run robot_front_end multi_trajectory_playback_node log/2026_10_8_Shift
```

新数据集可直接平铺 `local_data_id_XXX.db` 并用 `dataset.json` 指定文件，仍兼容
每台机器人一个子目录和 `logger.db` 的旧布局。汇总工具和目录规则见[数据记录目录](data_recording_layout.md)。
程序只读取本地数据，不读取 OdomDist 接收库。程序以数据库内的
`robot_id` 为准，不要求固定为三台；只要 UWB 测距图连通，就支持两台及以上机器人。

## 时间和数据处理

回放仅使用 UWB 的 `system_time`（毫秒）作为共同时间轴，不再根据测距曲线估计和叠加时钟偏移。
新记录的 RTK 使用 `uwb_system_time`；schema v2 的 RTK 通过原始 `uwb_local_time` 关联帧后
读取该帧的 `system_time`，不会用本地时间安排回放。缺少 `system_time` 的旧数据库会明确报错，
应选择离线处理后的 `_Shift` 副本。双向测距在共同时间轴上配对取平均，缺少一侧时使用已有的一侧。

历史 `_Shift` 数据库中的 `system_time` 是根据双向测距估计的合成共同时间，不是恢复出的设备原值。
偏移模型、质量限制见各目录的 `alignment_report.json` 和数据库 metadata。

所有 RTK 经纬度以最小 robot ID 的第一条有效 RTK 为 ENU 原点。UWB 连线使用有符号的相对误差 `(UWB测距 − RTK水平距离) / RTK水平距离`。
所有连线共用 −20%～+20% 色标：0%绿色；负值按绿→青→蓝→紫变化，正值按绿→黄→橙→红变化；
超出范围时颜色饱和。图例显示百分比与公式。RTK距离无效或不超过1毫米时不画连线，
UWB数据缺失仍沿用原有插值/间断判定，不改变测距合并和定位算法。

## 算法和对齐

- `Basic Least Squares`：全段测距和本地里程计的二维最小二乘相对变换，再沿连通图建立全局关系。
- `Two-Stage GNC`：第一阶段用鲁棒损失估计机器人对相对变换；第二阶段在机器人位姿图上逐步收紧
  鲁棒尺度，降低不一致边的权重。

两种算法都只用 Odometry 和 UWB，并在加载时对完整数据离线求解一次静态的本地到全局变换。
RTK 不参与定位，只用于显示对齐和误差评估。

右上定位视图支持 `Raw Gauge`、仅旋转的 `Yaw Aligned` 和完整 `SE(2) Aligned`。
左下匹配图和右下误差图始终使用全机群共同求出的一个 SE(2) 变换，不对每台机器人单独匹配。
总体误差为同一时刻所有有效机器人位置误差的 RMSE。

四个面板支持单独最大化，Esc 恢复。轨迹图支持滚轮缩放、左键拖动和双击自适应。
