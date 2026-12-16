# 启动策略调整：人工验收标记不阻止激活

按用户要求对齐ROS参考项目：commissioned及commissioning各项只作历史记录，不阻止真机启动或激活。没有伪造已验收状态，个人配置中的false可以保留。电机TIMEOUT不读写，不因其为0而拒绝启动。

保留真实transport、明确设备、数值/量程/接口校验、设备身份与占用检查、实时反馈/命令超时、claim及力矩联锁。仍从inactive启动，必须显式请求使能。正常停用时发送失能；程序还能运行且总线可用时异常也会尽力失能。这不保证电脑卡死、断电或USB/CAN断开时失能命令能送达，不能替代电机端断流保护及物理断电。

## 完整命令

终端A（保持运行）：

```bash
cd ~/Desktop/llq
tools/llq leader profile:="$HOME/Desktop/llq/config/leader.zero_20261215_235243.yaml" rviz:=true
```

终端B：

```bash
cd ~/Desktop/llq
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 control list_hardware_components
ros2 control list_controllers
```

确认两者inactive、支撑机械臂并准备物理断电后，以下命令会真实使能并出力：

```bash
python3 tools/leader_power.py on --supported-and-authorized
ros2 topic echo /leader/status --once
```

重力与MIT kp/kd渐入4秒。停止前先支撑，停止会失去托举：

```bash
python3 tools/leader_power.py off --supported-and-authorized
```

再在终端A Ctrl+C。电脑端反馈超时不能替代电机端独立保护。本策略变更不表示实际机械限位、标定、量程或断流动作已经完成验收。

此文覆盖旧文档中commissioned及TIMEOUT等人工勾选项阻止启动的历史描述。代码修改与离线测试未发送真机命令。
