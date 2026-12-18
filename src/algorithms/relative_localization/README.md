# 多机相对定位

`relative_localization` 从 OdomDist 获取各机本地里程计和机间 UWB 测距，以本机里程计坐标系为参考，估计对端里程计坐标系到本机里程计坐标系的固定变换。估计成功后，节点将该变换与持续输入的里程计组合，发布当前相对位姿。实时解算和 OdomDist 回放共用求解器。

## 算法

二维算法的推导见 [V1 至 V3 算法详解](docs/relative_localization_v1_v3.md)。

| 版本 | 启动参数 | 求解方式 |
| --- | --- | --- |
| 二维 V1 | `basic_ls_v1` | 对每条机器对测距边扫描航向角，用线性最小二乘求平移，以几何测距误差排序。从本机出发沿低测距残差的有效边构成生成树，再组合各机变换。 |
| 二维 V1 备选 | `two_stage_gnc_v1` | 对边使用稳健测距代价，然后把有效边对应的变换用于位姿图迭代细化。 |
| 二维 V2 | `huber_tree_v2` | 用 Huber 损失拟合机器对变换。大测距残差的增量影响受到抑制。排除存在近似等价解或局部不可观测的边，再沿生成树组合变换。 |
| 二维 V3 | `huber_bias_v3` | 加速 V2 的 360 点航向粗搜索，用于生成同一类稳健机器对解。以树解为锚，在满足检查条件时联合使用当前样本中的有效测距边，细化水平变换并估计每条链路在该窗口内的常值测距偏差。 |
| 三维 V1 | `v1_huber_graph_3d` | 使用重力对齐的里程计与 UWB 斜距，估计 XYZ 平移和相对航向。根据有效链路构建候选，再联合优化参考机可达的对端。 |
| 三维 V2（默认） | `v2_huber_graph_3d` | 联合估计三维相对变换与每条链路的常值测距偏差，用连续时间块检验高度候选。 |

二维版本沿用原有算法名，也接受 `v1_basic_ls_2d`、`v1_two_stage_gnc_2d`、`v2_huber_tree_2d` 和 `v3_huber_bias_2d`。两种维度各自编号。

### 三维 V1 与 V2

三维解算估计里程计坐标系之间的 XYZ 平移和绕重力方向的航向。节点发布 XYZ 与四元数。固定变换四元数只含航向，实时位姿由两机对齐后的完整里程计姿态与固定变换合成。二维输出的 Z 为零，姿态用纯航向四元数表示。

三维 V1 使用中心化航向搜索、两种高度方向的初值和 0.30 m Huber 损失。图优化保留有限候选，参考机通过有效边能够到达的对端才参与解算。近似等价且位姿明显分离的候选会产生 `ambiguous` 诊断。位姿差门限为 0.50 m 或 10°，对应的 Huber 评分差上限为 0.010 m。

三维 V2 用残差 `||T_i p_i(t) - T_j p_j(t)|| + b_ij - d_ij(t)` 联合估计位姿和当前窗口内各链路的常值偏差。各机的起始高度独立求解。高度明显分离的候选需要通过跨时间块的测距对比，随后用全部样本细化通过验证的候选。纯水平运动或各机同步升降时仍可能出现镜像歧义。高度歧义或验证样本不足时，诊断状态为 `height_unconfirmed`。通过验证的 V2 解会将诊断字段 `link_bias_refinement_applied` 设为 `true`。有歧义的解算结果不会替换本次 run 已发布的有效解。

V2 将统一的 UWB 时间范围均分为九段，每三段留出一段验证。对于 Z 平移相差至少 0.30 m 的候选，只比较受影响链路的 Huber 测距分数，要求训练候选在至少两段留出数据中分别领先 0.01 m，再用全部样本细化。估计的每条链路偏差限制在 0–1.5 m，并使用向零收缩的先验。

### 二维 V1–V3

对齐后的每条边包含本地坐标 `p_i(t)`、`p_j(t)` 和测距 `d_ij(t)`。固定航向后，V1 用两条平方测距方程作差得到平移的线性方程，以首个样本为基准。V2 改用全窗中心化的平移方程，在几何测距残差上对各候选做 Huber 精化，再比较候选的代价和位姿分离程度。V3 在粗搜前汇总关于航向正弦和余弦的二次项，并在联合阶段使用残差 `||T_i p_i(t) - T_j p_j(t)|| + b_ij - d_ij(t)`。其中 `T_i` 是第 i 机到参考机的平面变换，`b_ij` 是该链路的偏差估计，带有朝零收缩的先验。

### V3 的联合细化条件

V3 的粗搜索复用样本的累积统计量，需要复核时采取逐样本的精确计算。后续联合细化以本机为固定参考，对几何预测距离与实测距离之差使用 Huber 损失，同时估计每条链路在该窗口内的常值测距偏差。位姿锚定抑制激励不足时位姿和偏差互相补偿。

1. 树解至少包含两个对端。本机和所有对端需要通过合格边互相连通，每台飞机至少连接两条合格边。这些边需要是 V2 的有效边，局部可观测性比至少为 `1e-3`，几何测距 RMSE 不超过 1.5 m，且相邻快照的可用样本数或最新对齐样本有变化。三机时三个机器对都需要通过检查。不同边的对齐样本可以来自窗口内不同时间。
2. 连续解算中，对端集合保持一致，各对端树解与稳定性锚点的坐标系原点平移距离不超过 1 m，航向差不超过 5°。这个状态按 UWB 输入截止时间至少保持 30 秒。条件失效后重新建立锚点。实际等待还取决于解算周期与数据到达情况。
3. 细化时每条边最多均匀抽取 160 条样本，中心化平移的每个分量最多调整 1.5 m，航向最多调整 12°，每条链路的偏差绝对值最多为 0.375 m。候选仅在有限且目标函数严格下降时被接受。

条件不满足或候选不可用时，V3 输出该次快速树解。解算诊断中的 `link_bias_refinement_applied` 表示本次输出是否应用了偏差联合细化。三角形和其他额外边可以补充约束，翻转分支能否区分仍取决于随时间变化的观测几何。

## 启动和切换

加载工作空间的 `install/setup.bash` 后，可在整机启动时显式选择二维 V3。

```bash
ros2 launch swarm_robot_bringup robot_launch.py relative_localization_algorithm:=huber_bias_v3
```

记录器与实时输入已启动时，可单独运行定位节点。

```bash
ros2 launch relative_localization online_relative_localization.launch.py algorithm:=huber_bias_v3
```

整机启动、独立节点和回放默认使用 `v2_huber_graph_3d`。把启动参数值换成表中的其他算法即可切换，启动日志会打印实际选择的算法。

若要更改长期默认值，修改对应启动文件中的 `default_value`，然后重新构建该文件所属的包。整机启动的参数名为 `relative_localization_algorithm`，单独启动定位节点的参数名为 `algorithm`。 [整机启动文件](../../applications/swarm_robot_bringup/launch/robot_launch.py) · [定位节点启动文件](launch/online_relative_localization.launch.py)

## 采样与发布参数

整机 launch 用 `relative_localization_config:=/path/to/params.yaml` 指定参数文件。定位和回放 launch 用 `config:=/path/to/params.yaml`。 [默认参数文件](config/online_relative_localization.yaml)

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `first_solve_delay_sec` / `solve_period_sec` | 60 / 120 s | 第一次解算尝试所需的最小观测跨度，以及相邻尝试的最短间隔。 |
| `history_duration_sec` | 0 s | 进入采样的历史长度。0 表示使用本次记录中已对齐的全部历史。 |
| `sample_count_per_pair` / `min_samples_per_pair` | 500 / 20 | 每条机器对边的采样上限和参与求解的最低样本数。超过上限时沿时间顺序均匀抽取。 |
| `odom_max_gap_ms` / `alignment_wait_ms` | 250 / 250 ms | 里程计插值允许的最大时间间隔，以及等待远端数据送达的时间。 |
| `min_observability_ratio` | `1e-6` | 边的测距残差雅可比最小与最大奇异值之比的下限。 |
| `publish_rate_hz` | 20 Hz | `current_relative_poses` 的发布频率。坐标系变换按解算周期更新。 |

输入话题默认为 `localization_input`，由 OdomDist 记录器发布。固定坐标系变换和当前相对位姿分别发布到 `initial_relative_transforms` 和 `current_relative_poses`，解算诊断发布到 `localization_diagnostics`。记录布局和实验目录见 [数据记录与回放说明](../../../docs/data_recording_layout.md#在线相对定位)。

## 回放与比较

对同一份归档用相同的接收机、采样配置和截止时刻比较算法。每次运行使用不同的、尚未创建的 `result_dir`。

```bash
ros2 launch relative_localization replay_relative_localization.launch.py \
  run_dir:=/path/to/receiver_001/run_000001 \
  algorithm:=huber_bias_v3 speed:=0.0 result_dir:=/path/to/replay_v3
```

`speed:=0.0` 取消到达节奏等待，保留原来的观测顺序和时间戳。输出 `localization_attempts.jsonl` 和 `current_relative_poses.csv`。三维 CSV 在原有列后增加 `z,qx,qy,qz,qw`，三维 JSON 也包含高度与四元数。比较计算耗时时，可用诊断中的 `solve_ms`，并单独检查首次有效输出需要积累的观测时间。

比较解算精度时，可用固定解 RTK 的水平相对向量作为独立参考，在统一的参考系和相同时刻上评估。未来未参与拟合的 UWB 可以检验测距预测，镜像分支或链路偏差也可能产生很小的测距残差。可结合输出覆盖率、分时段误差和首次达标时间，识别只在启动期成立的收益。显著高度差会影响二维拟合。两种模式都受时钟对齐、里程计漂移和随时间变化的测距偏差影响。

本次 V1–V3 的实测对比图和数值表存放在工作空间根目录的 `temp/relative_localization_v1_v3/`。
