# 从臂串口诊断与接线历史

> **本方案整体已被逐飞无线串口方案取代（2026-12-17 联调起使用 SEEKFREE 无线模块 /dev/ttyACM0）。本文仅作 4Pin 接线与诊断历史记录。**
>
> **2026-12-22 更新：旧 `dual_arm_teleop` 镜像路径（`mirror_node`、`mirror.wireless.yaml`、`teleop.launch.py`、`tools/llq hardware`）已删除。当前从臂联调使用 `follower_fw/tools/gravity_follow.py`。本文引用的旧配置与命令不再可用。**

> **当前查询应答整理版：USART1，PB7 RX、PA9 TX，AF7。** 115200、8N1；对端TX接PB7，对端RX接PA9，GND共地。临时2Hz主动广播已关闭，GET_STATUS查询后才回复同序号STATUS+ACK。此前同接线诊断版已完成一次完整双向往返；该整理版随后已烧录，10～20秒查询可双向应答，但出现reason4传输故障锁停，CAN未记录故障，不能宣称稳定；后续新增UART首次故障记录版，仅离线修改，尚未烧录。以下PG9/PG14与主动广播章节是历史记录，不适用于最新固件。

## UART故障记录版（待烧录）

新增首次UART故障诊断，不放宽保护：PE/FE/NE/ORE、RX满、TX满、TX停滞分别计数，保留首次原因、寄存器与队列占用，直到重启。首次magic提交后才有效；协议CRC字段为主service时刻快照，非IRQ时刻。可用`python3 tools/follower_debug_snapshot.py --read-stlink`只读查看，但必须确认当前ELF与C板实际程序一致；默认不加该参数仅dry-run。

新诊断版仅离线编译，不能拿新RAM地址直接解释仍运行旧程序的C板。继续查询已有锁停不会自动清除故障。详细布局和验证见[UART诊断修改记录](<../../reports/follower_uart_first_fault_validation.md>)。

## 接口确认

用户确认的GPIO对应STM32F407 USART6 AF8：PG9为C板接收RX，PG14为C板发送TX。这是用户所指的4Pin口；接口编号、物理针序和供电极性仍须看实物丝印/原理图，不能仅凭4Pin外观断言。

| C板信号 | 接无线模块/USB-TTL |
|---|---|
| PG9 RX | 对端TX |
| PG14 TX | 对端RX |
| GND | 对端GND |

115200、8N1、无硬件流控。UART是3.3V逻辑域，不接RS232电平，供电脚不得猜测。连接无线模块时仍需配对和透传配置，UART115200不证明空口吞吐足够。

## 已验证USB版备份

改动前完整归档[USB零位验证成功版本](<../../backups/llq_usb_zero_verified_20261216_033042.tar.gz>)，包含源码、文档、配置、工具、报告以及ELF/BIN。SHA256：

```text
87576480652865ddb9dc61f6151ace1b8eb40692f37a11ecfc9ad4a5050f1bf7
```

该USB版现场验证：七轴新鲜反馈健康、全部失能，用户确认参考姿态零位中位数均为0，见[标零记录](<../../backups/leader_config_history_20261222/follower.zero_20261216_032433.json>)与[验证报告](<../../reports/follower_readonly_20261216_032809.json>)。备份保留不覆盖；需要恢复时先解包到另一个新目录核对，不直接覆盖运行工作区。

## 本轮改动与不变项

当前源码改为USART6唯一控制输入，不混用USB解析器；USB源保留作历史恢复/独立回归，不代表当前固件有USB串口。标定offset、电机量程、CAN1 IDs1～4/CAN2 IDs5～7、500Hz控制及有界仲裁重试/首次故障诊断保留。

用户姿态采集只完成软件零偏；direction+1、外部ratio1、±3rad界限仍未验证。status未标定提示仍保留，不伪称完成方向/倍率/机械精度验收。

## 持续发送诊断版

后续按用户要求新增上电自动STATUS广播：PG14 TX每500ms发送一个72字节二进制状态帧（2Hz，144B/s），起始`AA 81 seq 42`，CRC16与原协议一致，seq逐帧递增。**不是ASCII文字**，串口助手须用十六进制接收查看。无需电脑先发送查询，CAN故障时也发送状态，但无效反馈不能当作真实角度。

广播不刷新命令/目标watchdog，不使能、不发运动目标，不清锁；接收原命令仍有效，所以诊断时不要发送控制指令。无数据可能来自接线/无线/波特率等；收到广播只能验证C板到电脑方向，不证明电脑到C板方向。固件编译与全回归通过，尚需用户确认烧录。

## 上位机

原无线配置 `mirror.wireless.yaml` 已随旧镜像路径删除；当前主机为 `follower_fw/tools/gravity_follow.py`（异步 0x14 目标、1 s 状态查询、C 板 300 ms 目标超时）。直接USB-TTL也用这类显式串口模式与CRC协议握手，不假冒原生USB cafe:4001。

只读测试（烧录并接线确认后才执行）：

```bash
cd /home/ubuntu-24-04/Desktop/llq
python3 tools/follower_readonly.py --port /dev/REPLACE_WITH_CONFIRMED_ADAPTER --transport wireless_uart
```

仅GET_STATUS，不使能、不发目标、不复位、不置零。必须反馈flags健康，不能将无反馈0作为零位验证。串口号需人工确认，原生USB旧端口不适用于此版。

无线协议预算约1290B/s有效双向帧，参考680B/s模式不足。高吞吐模式须实测（预算至少5KB/s及满足延迟窗口），不应靠放宽超时掩盖差链路。

## 构建及上机边界

```bash
make -C follower_fw test
make -C follower_fw -j2
python3 tools/follower_protocol_check.py
```

本轮仅修改/离线编译，不自动烧录。已运行的C板仍是USB零位版，除非用户后续明确授权烧录。新UART版的真实收发、溢出、噪声、丢链及电机行为仍需受控验证；以前UART收不到字节的问题不能仅凭新代码宣称解决。烧录须电机动力关闭、C板合适供电，完成后先只读反馈，不直接enable/follow。
