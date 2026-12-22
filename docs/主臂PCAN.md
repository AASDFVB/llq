# 主臂改用PCAN / SocketCAN

> 最新：用户再次明确只复制参考运行逻辑，保留七轴和已调KP/KD。reference_runtime=true采用同步ReferenceBus，动态寄存器读取、FB/FC启用、ERR/陈旧反馈缓存、发送错误处理、软限位与五轮zero后FD均参照参考；不再保留旧运行状态/命令看门狗/硬限位/总PD预算停机。详见同目录《参考项目运行策略.md》。取消保护不代表ID6/7通信已修复；launch仍inactive，显式启用由用户操作。

当前选用配置config/leader.bounds628.yaml已将transport改为socketcan、device改为can0；CAN 1Mbps。原串口配置已归档到 `backups/leader_config_history_20261222/leader.damiao_before_pcan_20261216_053612.yaml`。离线校验确认仅这两项不同。

七轴ID1～7、反馈ID0x11～0x17、零偏、KP/KD、重力参数和限位保留；j1力矩限值28Nm、其余10Nm。仍是七轴LLQ控制，不复制参考项目六轴模型。reference_runtime=true时200ms只用于对外新鲜度；configure必须MST寄存器应答，但activate不再要求fresh/ERR1确认。同配置为false时才恢复旧启动探测、反序400us和运行200ms等保护。

## 连接与接口准备

停止旧主臂ROS进程，可靠支撑并确认电机失能。更换适配器时先切断动力，按硬件定义连接PCAN的CAN_H/CAN_L及参考地，确认终端电阻。不要把原串口适配器同时作为第二个控制主机发指令。

2026-12-16 05:36检查时没有can接口，USB枚举未发现PCAN，故没有打开或测试真实CAN设备，尚未验证连接。

PCAN连接后，在终端配置接口（这些命令配置网卡，不发送电机使能命令）：

```bash
sudo modprobe peak_usb
ip -details link show can0
# 仅在确认can0属于目标PCAN、且没有其他程序使用时执行：
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details -statistics link show can0
```

如名称不是can0，先确认设备身份，再将配置device改为实际接口。YAML的bitrate不会替代Linux接口配置，驱动只绑定现有SocketCAN接口。

## 启动

```bash
cd ~/Desktop/llq
source /opt/ros/jazzy/setup.bash
source install/setup.bash
tools/llq leader profile:=$PWD/config/leader.bounds628.yaml rviz:=true
```

此命令不自动使能。先检查日志与接口错误统计；如需要失能主动采样，应使用SocketCAN专用工具，当前tools/leader_angles.py和capture_zero.py是达妙串口采样工具，不能用于PCAN，不要运行它们误操作其他串口适配器。leader_power.py仍是ROS服务控制，可保留但不应在未核实链路时贸然on。

退出并重启主臂进程才加载新配置；配置切换本身不需编译或烧录C板。实际丢帧/动态出力需另行安全验证。
