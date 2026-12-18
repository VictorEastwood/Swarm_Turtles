# 达妙电机 SocketCAN 驱动

ROS 2 Humble 单节点管理多条 Linux SocketCAN 总线。使用双路 USB2CANFD 时，模块应已运行
SocketCAN 固件，内核能识别对应的 CAN 网络接口。驱动不依赖厂商 USB SDK。

## 配置和启动

在工作空间根目录操作。显式指定源文件后，即使使用普通的复制安装，初始化脚本和
ROS 也会读取同一份 YAML。仅修改 YAML 无需重新编译。各终端需使用相同的环境变量。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export DAMIAO_CONFIG_FILE="$PWD/src/drivers/damiao_motor_driver/config/motors.yaml"
bash scripts/init_can.sh --dry-run    # 检查参数，打印命令，不操作设备
bash scripts/init_can.sh              # 先停用电机和其他总线用户，此步会重设接口
bash scripts/init_can.sh --check      # 只读检查实际接口
ros2 launch damiao_motor_driver damiao_motor.launch.py
```

仅配置系统接口需要网络管理权限。初始化会先检查所有接口，依次配置并回读。
如中途某一路设置失败，前面的接口可能已生效。修正后应重新初始化并检查全部接口。
Launch 自动执行只读检查，禁止带着错误的总线模式或速率启动。直接运行节点会绕过
Launch 的速率检查。修改参数后重启节点，改变接口参数时也要重新初始化总线。

独立部署可运行 `ros2 run damiao_motor_driver configure_can --config /absolute/path.yaml --check`。
不传 `--check` 时需要 CAP_NET_ADMIN。单独启动也可显式传递
`config_file:=/absolute/path.yaml`，其优先级高于 `DAMIAO_CONFIG_FILE`，最后回退到包内安装的
`config/motors.yaml`。旧版 `can_interface: can0` 配置仍然有效。单通道时可同时给初始化脚本传
`--interface can1` 和给 Launch 传 `can_interface:=can1`，只覆盖物理接口名。

## 配置规则

- [默认配置](config/motors.yaml) 沿用四台 DM2325、速度控制、can0、经典 CAN、1 Mbps。
- [混合示例](config/motors.example.yaml) 分别使用经典 CAN 和 CAN FD。改为双路经典 CAN
  时，将第二路的 `mode` 改为 `CAN`，删除显式的 FD 发送格式（如有）。改成双路 FD
  时，给两路分别配置 `mode: CANFD` 和 `dbitrate`。
- `can_interfaces` 列出要打开的全部接口。多通道时每个电机必须指定
  `motor_config.<名称>.channel`。单通道省略时使用唯一的总线。新旧通道列表不可混用。
- 电机 `can_id` 为 1 到 15，全局唯一。`master_id` 为 0 到 2047，同一通道内唯一。
  跨通道可以复用反馈 ID。仅移动电机所属通道时，无需调整底盘配置。
  更改电机 ID 时，底盘的 `motors.can_ids` 也需与实际轮序一致。
- 通道参数位于 `can_config.<接口名>.*`。

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| mode | CAN | CAN 或 CANFD |
| bitrate | 1000000 | 仲裁段速率，单位 bit/s |
| dbitrate | 无 | CANFD 必填，不低于仲裁段速率 |
| tx_frame | 跟随 mode | CANFD 接口也可以指定 CAN，接收同时支持两种帧 |
| brs | false | 仅 FD 发送时生效，启用数据段速率切换 |
| restart_ms | 100 | 内核 BUS-OFF 自动恢复间隔，0 表示关闭 |

FD 使用现有达妙协议的 4 或 8 字节载荷，接收端丢弃超过 8 字节的报文。
电机固件须支持所选帧格式、速率及协议。修改本机 YAML 不会修改电机内部设置。
控制模式支持 MIT、POSITION_VELOCITY 和 VELOCITY，映射范围取自内置型号表。

## ROS 接口和故障处理

命名空间默认 `/damiao`。话题为 `motor_commands` 和 `motor_states`，服务为
`enable_motor`、`disable_motor`、`set_zero_position`、`read_parameter`。
状态中的 `can_interface` 表示该电机实际所在接口，多路时数组头的 `frame_id` 为空。
启动不主动使能或读寄存器。只有驱动认为已使能、控制模式匹配的电机才会接受运动指令。
服务发送成功只表示报文已交给内核，实际状态请检查反馈。

- `feedback_timeout` 用于更新每台电机的 `online`。反馈超时本身不会触发整车停车。
- 默认配置保留 `disable_on_command_timeout: false`。设置为 true 后，收到首次运动指令后
  若指令中断超过 `command_timeout`，驱动尝试失能对应电机。
- 收到 BUS-OFF、接口断开或发送重试耗尽时，阻止全部通道继续使能和运动，
  并尝试失能所有已使能电机。排查并恢复总线后需重启节点。失联总线不能保证传递
  失能报文，实际设备需要电机自身的通信超时保护及独立急停。
- 退出时按 `disable_on_shutdown` 尝试失能。不要在通电运动中重配接口或切换线缆。

## 测试

```bash
colcon test --packages-select damiao_motor_driver --event-handlers console_direct+
colcon test-result --test-result-base build/damiao_motor_driver --verbose
```

自动化测试以本地数据报套接字替代物理 CAN 设备，覆盖报文封装、双路路由、寄存器、
超时失能和 BUS-OFF。另可使用已创建的 vcan 设备测试，vcan 跳过物理速率配置。
