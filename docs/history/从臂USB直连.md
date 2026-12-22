# 七轴从臂C板原生USB直连（已验证备份版）——已废弃

> **2026-12-22：对应的 `mirror.usb.yaml` 与 `dual_arm_teleop` 镜像节点已删除，本文命令不再可用。**

> 后续按用户要求源码改为[4Pin USART6](<从臂4Pin串口.md>)。USB正常通信与零位验证成功版本已[完整备份](<../../backups/llq_usb_zero_verified_20261216_033042.tar.gz>)；下文“当前”指该USB版本设计，不代表新UART固件仍提供USB控制。

## 当前目标与范围

本版本采用C板原生USB FS CDC，替代无线USART6作为唯一控制输入；不混用USB/UART解析器。修改与离线构建不等于已经烧录，实际枚举和七轴反馈必须烧录后单独验证。USB使用PA11/PA12，不是ST-LINK的调试USB口，也不是外接CH340串口。

## 固件与上位机

- [固件说明](../../follower_fw/README.md)，七轴电机表、CAN1 IDs1～4 / CAN2 IDs5～7、500Hz POSVEL与软件零位不因USB更改。
- 原生USB配置 `mirror.usb.yaml` 已删除（原为：usb_cdc、显式端口、50Hz目标/20Hz状态、七轴全部映射、0.2s反馈新鲜度、0.25rad/s和0.005rad单步上限）。
- USB设备期望VID:PID cafe:4001。波特率115200只是CDC line coding，不是USB空口速率。不猜ttyACM编号，不使用主臂设备。
- 新配置仍含未校准映射：direction/ratio/offset与±3rad从臂界限是固件占位，不能据此认为机械安全或零位已完成。

## 离线验证（无硬件）

```bash
cd /home/ubuntu-24-04/Desktop/llq
make -C follower_fw test
make -C follower_fw -j2
python3 tools/follower_protocol_check.py
tools/llq build
tools/llq smoke --usb-profile
```

模拟测试使用mock transport，不会打开USB或使能电机。

## 后续上机流程

1. 机械臂可靠支撑，独立急停可用，关闭电机动力电源而保留C板烧录供电。
2. 用户确认后通过ST-LINK烧录新版固件并校验，默认disabled；本页不提供自动烧录脚本。
3. 使用支持数据传输的USB线连接C板原生USB接口，确认枚举cafe:4001及唯一设备序列号。
4. 电机上电后，先只发GET_STATUS，核对七轴反馈及fault标志，不发enable/target/reset。电机未供电时只能验证USB，不能假称读到角度。
5. 确认摆好URDF参考姿态、方向与外部传动比，再采集稳定原始角度计算软件offset；不发送电机内部置零指令。
6. 零位和限位验证后才显式enable、follow；掉线/STOP后不自动恢复。

主臂已另行启动且确需运行镜像节点时，用明确确认的从臂USB端口替换占位：

```bash
cd /home/ubuntu-24-04/Desktop/llq
source /opt/ros/jazzy/setup.bash
source install/setup.bash
FOLLOWER_PORT='/dev/serial/by-id/REPLACE_WITH_CONFIRMED_LLQ_FOLLOWER'
# 旧命令（已删除）：ros2 run dual_arm_teleop mirror_node --ros-args \
#   --params-file src/dual_arm_bringup/config/mirror.usb.yaml \
#   -p follower_port:"$FOLLOWER_PORT"
```

该命令不自动enable或follow；它也不是纯只读采集工具，运行异常/退出可能尽力发ESTOP。标零前可使用专门的[只读工具](<../../leader_ws/tools/follower_readonly.py>)，仅GET_STATUS，退出仅关闭串口：

```bash
python3 tools/follower_readonly.py --port "$FOLLOWER_PORT" --transport usb_cdc
```

无回包时返回非零退出码，并保存采集报告；报告中的位置必须同时结合反馈flags判断，不能将无反馈零值标定。该工具不会自动写offset或计算为已确认机械零位。

## CAN故障诊断

USB可正常回包但reason4时，不应直接认为需要降频。可在明确授权下用ST-LINK读取RAM与CAN寄存器；新工具默认仅离线显示目标符号，绝不halt/reset/写内存：

```bash
python3 tools/follower_debug_snapshot.py  # 默认dry-run
# 仅在C板运行与当前build一致的ELF、且已明确授权只读调试时：
python3 tools/follower_debug_snapshot.py --read-stlink
```

快照是运行中非原子读取。首次故障记录保存在RAM：包含magic/version、来源、原因、总线/邮箱、TSR/ESR、帧龄、时间及反馈/使能掩码；另有每路仲裁丢失、重试、成功及故障计数。只有magic/version完整匹配才视为已提交的首次故障，普通reset命令不擦除首次记录。新固件烧录/复位后才适用对应符号地址；不能拿新ELF地址解读旧固件。原始报告保存在reports目录，故障修复须通过实际七轴新鲜反馈复测，而非仅看USB可用。

## 限制

USB连通不等于CAN健康。此前ST-LINK观察到的reason4硬件/传输故障不能因换USB而视为已经解决。CAN故障时FD只是尽力发送；STOP的位置保持不是机械制动，失能可能重力下坠。实际USB枚举、拔插、长时间反馈、各型号电机的disabled查询及使能行为均须现场验证。
