# 历史无人机实验命令

小车请按 [Swarm_Turtles 采集端说明](../README.md) 操作。下方为原工程存档，旧 Agent 会占用小车的 MicoVIO 串口。

启动nlink_parser服务

```bash
ros2 launch nlink_parser nlink_parser_launch.py
```

启动mid360驱动
无界面
```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

带rviz
```bash
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
```

启动fastlio
带rviz
```bash
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml
```
无界面
```bash
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml rviz:=false
```

静默启动顺序：
```bash
ros2 launch nlink_parser nlink_parser_launch.py
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml rviz:=false
ros2 launch ui_logger ui_logger.launch.py


ros2 launch swarm_robot_bringup robot_launch.py
```
ssh:
```bash
ssh -Y nvidia@192.168.2.176
ssh -Y nvidia@192.168.2.218
ssh -Y nvidia@10.15.197.231
```

ros2 pkg create swarm_robot_bringup --build-type ament_cmake --dependencies rclcpp


```bash
#GNSS_Logger
ros2 run data_logger gnss_logger_node
```

```bash
sudo MicroXRCEAgent serial --dev /dev/ttyCH343USB1 -b 921600
```

```bash
MicroXRCEAgent udp4 -p 8888
```

```b
