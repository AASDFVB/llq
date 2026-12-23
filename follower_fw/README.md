# 七轴从臂固件（USART1 PB7 RX / PA9 TX 查询应答版）

## 当前实验分支：C 板静态重力补偿（仅离线验证）

下文原 UART/POS-VEL 记录为历史资料；当前源码发送 **MIT** 帧，总线分组为 **CAN1：ID 1–3；CAN2：ID 4–7**。仍使用 USART1 PB7 RX / PA9 TX，115200 8N1。原 `0x02` 位置模式仍无重力前馈。

**构建版本必须区分：** `make all` 保留 KEY 授权启动，输出 `build/follower.elf` 和 `.bin`；`make boot-gravity` 输出独立的 `build/follower_boot_gravity.elf` 和 `.bin`。后一版本完全按参考固件 `igh6_jxb` 的上电行为运行，在 C 板上电或 MCU 复位后可能自动出力，不能作为普通版替换烧录，未做实机验证。

- 上电版约 100 ms 发清错帧，约 200 ms 开始持续轮询并给未报告已使能的电机补发使能帧；电机晚就绪时无限重试。没有预检锁停、`reason=5`、KEY 停止、软件急停、本地位置限位/力矩/跟踪锁停；重力前馈按原固件分轴电机侧上限饱和（J0/J5 10 N·m，J1 54 N·m，J2–J4 28 N·m），超限截断后继续，不锁停。**软件不再提供停机保护，运行时必须依赖独立硬件急停/切断动力。**
- 参考上电版的六轴手臂 active/跟随只要求 J0–J5；J6 夹爪不参与跟随，J6 未使能不会阻塞六轴手臂跟随。`0x11` 夹爪开合仍要求 J6 自己已使能并健康。
- 本地反馈超过 100 ms、任一轴未使能或反馈错误时，撤掉重力前馈和 PD，但保持电机使能并由上位机继续轮询；反馈恢复后重新 4 秒渐入。参考路径的 `enabled` 位现在同样要求反馈新鲜（`reference_fresh`）：反馈过期的轴计为未使能，`0x10` 不再把它报告为已使能，重试循环会继续补发使能帧；不会主动失能电机。CAN 发送/提交失败只计入丢包，不因单次发送失败锁停；CAN bus-off 按参考固件每 500 ms 尝试重启。通信/总线故障仍不能保证失能帧送达。
- 仅本地空载补偿不依赖主臂、KEY 或串口保活。跟随目标流超过 300 ms 未更新时退出位置跟随，保留本地空载重力补偿；新的变化目标会按参考固件自动重新接管。`0x15`/`quit` 在参考上电版只退出跟随，不关闭本地空载补偿；只有显式 `0x03` 失能或切断动力才停止。普通 KEY 版仍保留原有软件停机保护。

- 静态模型由原始从臂 URDF 和 CLI 配置生成。模型依据 J0–J5 实测角度及两指开度计算关节侧力矩；空载与 2.2 kg 负载增益独立，负载质心为 `j5_Link` 原点。J6 不输出重力前馈；默认仅阻尼，显式夹爪动作后位置保持。负载命令不验证抓牢。
- 新模式支持板载 **KEY（PA0，低电平按下）长按 1 秒** 请求使能，无需发送串口使能命令；必须先观察到稳定释放 40 ms，长按只触发一次，不能上电按住触发。按键请求要求未锁停、串口状态查询新鲜、七轴反馈新鲜且失能停稳。先自动读回 MST、P/V/T_MAX 和两组 XOUT/P_M，再走两阶段使能。运行中再次释放后长按会请求停机，须先支撑从臂和物体；故障后按键不能清故障。
- 重力模式参数由 CLI YAML 生成到 `app/gravity_ros_config.h`：方向、传动比、XOUT 零点、协议量程、普通 KP/KD、关节侧力矩约束、夹爪开合端点和普通增益，臂位置范围取 CLI 控制限位与规划限位交集。普通位置模式保留旧参数。重力模式使能后默认空载，前馈和 PD 按 CLI ramp_seconds 渐入；负载项单独按 transition_seconds 过渡。非零 KP 锁存使能位置；当前 CLI 六轴和夹爪正常 KP 均为零。
- 重力模式禁用普通位置目标。停机、故障和复位清除负载状态；凡要求串口保活的模式，通信超时会尝试全轴失能，不保持过期负载状态。CAN 断链不能保证失能帧送达，软件不是急停或防坠落装置。
- 每次启动的桥接只保存在 RAM，不修改 ROS 零点：两次读回差值绝对值须不超过 0.05 电机 rad，样本与差值变化须不超过 0.01 rad，并满足 ROS 角度范围；使能前后反馈与第二次 PM 差不超过 0.02 rad。查询单次 40 ms、总计 1500 ms 超时。任一失败保持禁用并锁停。失能或故障清除本次验证标志。CAN 寄存器无事务编号，依赖独占查询与静默间隔，无法区分恰好落入匹配窗口的迟到重复帧。自动检查并不证明整个机械行程或实时性已验证，仍需有支撑的实机验收。本次未烧录。

新命令沿用现有 CRC 帧及同序号 ACK/NACK：

| 命令 | 负载字段 | 行为 |
|---|---|---|
| `0x0B` | 空或 `7F` | 拒绝；重力模式必须由 KEY 长按授权并自动检查 |
| `0x0C` | `01` 或 `00` | 确认实际承重／已由外部支撑卸载；仅在已使能、健康、停稳且空载渐入完成后接收；不使能或移动夹爪 |
| `0x0D` | 空 | 同序号 `0x86` 状态再 ACK；11 字节依次为标定有效、重力模式激活、负载请求位（各 u8），基础渐入与负载渐变比例（各 float32 LE） |
| `0x0E` | 空 | 同序号 `0x87` ROS 坐标诊断再 ACK；30 字节依次为标定有效位、七轴新鲜有效掩码（各 u8），六轴角度 rad 和 J6L 位移 m（7 个 float32 LE）。无效位对应的数值不可使用。不授权运动。 |
| `0x0F` | 空 | 请求六轴回到 ROS 软件零位；ACK 仅表示接受，不代表到位。 |
| `0x10` | 空 | 同序号 `0x88` 回零状态再 ACK；3 字节依次为回零状态、全轴使能位、停止原因。 |
| `0x18` | 空 | 只读诊断：同序号 `0x84`（RSP_INFO）再 ACK；8 字节为两个 uint32 LE——板级 CAN 队列丢帧数、参考路径发送丢帧数。不使能、不移动、不复位 |
| `0x11` | `01` 张开、`02` 闭合、`03` 后接 float32 LE XOUT 目标 | 夹爪动作，使用 ROS 标定端点与 CLI jog 夹爪增益，到位继续保持；不自动检测抓牢。 |
| `0x12` | 空 | 同序号 `0x89` 再 ACK，3 字节：夹爪状态（0空闲/1运动/2等待到位/3保持/4故障）、动作（0无/1开/2闭/3夹住）、故障码。 |
| `0x13` | 空 | 普通 KEY 版准备六轴跟随；参考上电版拒绝该命令，由目标自动接管。 |
| `0x14` | 6 个 float32 LE | J0–J5 的 ROS 关节目标（rad）；参考上电版目标变化即接管，无需首帧对齐；普通 KEY 版仍要求首帧对齐。 |
| `0x15` | 空 | 参考上电版只退出跟随，保留本地空载补偿；普通 KEY 版仍锁停并尝试失能。 |
| `0x16` | 空 | 同序号 `0x8A` 再 ACK，状态 0=空闲、1=等待已对齐首帧、2=跟随、3=自动对齐中；参考上电版只用 0/2。 |
| `0x17` | 6 个 float32 LE | 普通 KEY 版显式对齐请求；参考上电版拒绝，无自动对齐步骤。 |

参考上电版取消 `follow-confirm`/`align-follow-confirm` 和自动对齐：目标变化即发送，目标不变不重发；C 板按参考固件以最高 2.5 rad/s 追目标、跟随目标限位为 **±2π rad**（超出整帧 NACK 2，不做逐轴裁剪），位置增益恢复用户原调好的 home 增益（关节侧 KP=`[80,150,130,150,120,30]`、KD=`[1.5,3.5,2.5,1.5,1.5,1.5]`，500 ms 渐入）；300 ms 无新目标退回本地空载重力补偿，新的变化目标自动重新接管。普通 KEY 版仍保留原有对齐命令。

空载遥操作使用 `tools/gravity_follow.py`，流程见仓库 `命令.txt` 第十六节。可选状态流模式（参考项目同款单向流）：`--stream --stream-hz 50 --target-hz 30 --no-poll`，C 板按 `0x19` 开启后每 20 ms 主动推 `0x8b`（20 字节，六轴 int16 mrad），主机不再轮询、目标按固定频率发送。默认关闭；无线带宽约 0.7 KB/s，50/30 组合需有线（实测 1.4 KB/s 会把模块缓冲塞满，从臂回放延迟约 4.4 s；无线用 10/10 后延迟 0.11 s）。另可用 `0x1A` 设置跟随限速 `--follow-slew`（0.1..2.5 rad/s，默认 2.5），目标更新稀疏时降低限速可把台阶匀速走完、消除抖动；无线推荐 `--stream --stream-hz 10 --target-hz 10 --no-poll --follow-slew 0.4`。该程序只读取主臂 ROS 反馈，不修改主臂重力控制或第七轴状态。主机按 50 Hz 读取，目标变化立即发送，目标不变时每 100 ms 重发同一目标以保持跟随；C 板按参考固件 2.5 rad/s 跟随，位置增益恢复用户原调好的 home 增益（关节侧 KP=`[80,150,130,150,120,30]`、KD=`[1.5,3.5,2.5,1.5,1.5,1.5]`，500 ms 渐入），跟随目标限位为 **±2π rad**（主机 `gravity_follow.py` 与固件一致；超出整帧拒绝，不做逐轴裁剪）。参考上电版没有软限位/力矩锁停，该门限不是机械安全限位，运动包络须由操作者保证。目标通过异步写发送，主机不等待每帧 0x14 ACK；状态查询改为每 1 s 一次，单次超时只报告并继续等待，约 2.5 s 无成功状态才暂停目标，不退出主机。目标流超过 300 ms 后由固件退出位置跟随并保留本地空载补偿；新的变化目标自动重新接管。主机主臂反馈过期时暂停发送，恢复后自动继续。J1–J5 跟随同向；J0 因主/从物理方向镜像，仅在参考跟随目标上取反，C板 J0 反馈和零点方向不变。参考上电版允许跟随中通过跟随终端输入夹爪开合和负载补偿命令（J6 需独立使能；回零仍拒绝）；夹爪不参与六轴跟随。参考上电版没有软件急停/本地锁停；主机检测到异常会发 `0x15` 退出跟随，但本地重力补偿可能继续，停机须可靠支撑并使用独立急停/切断动力。

跟随终端和无线终端都可以输入 `open-confirm`、`close-confirm`、`grip-confirm XOUT`、`payload-on-confirm`、`payload-off-confirm`；同一串口不要同时运行两个终端。夹爪运动阶段 KP=20、KD=1.5，到位保持阶段 KP=40、KD=2.1；力矩上限8 N·m，最大轨迹速度0.703125 rad/s，跟踪误差上限0.15 rad；OPEN/CLOSE/GRIP 到位容差均为0.2 rad；从 holding 启动新动作时直接以当前反馈位置为起点，不再要求贴近旧保持目标（速度仍需≤0.05 rad/s）。实际夹牢并核对状态后可输入 `payload-on-confirm`；C 板要求 gripper=HOLDING、action=GRIP，且当前 J6 与夹持目标误差 ≤0.2 rad；先可靠外部支撑并卸载再输入 `payload-off-confirm`，等待 scale=0 后才可张开。负载开启或渐出时禁止任何新夹爪动作，回零运动与夹爪动作互斥。夹住到位并不证明有足够夹持力，8 N·m不是夹持力认证。当前仍禁止带载回零。

```text
open-confirm            # 张开至 ROS 全开端点
close-confirm           # 闭合至 ROS 全闭端点
grip-confirm -0.317103  # 电机侧 XOUT 夹持目标；仅在物体和位置未变且现场确认后使用
payload-on-confirm      # 实际夹牢并确认 2.2kg 负载后开启补偿
payload-off-confirm     # 先可靠支撑重物并确认不再承重，再退出补偿
quit                    # 只退出跟随和保活；本地重力补偿可能继续
```

`#` 后的文字是说明，跟随终端和无线终端会忽略；实际输入时可不写。

回零仅在空载、重力渐入完成、七轴健康、臂停稳时接受；不自动使能、不自动避障。夹爪已支持主动位置保持，但带载回零尚未完成验证，仍禁止带载回零。先用 0.5 秒渐入位置增益，再按五次曲线同步回零，最高速度 0.703125 rad/s；KP/KD 取当时 ROS CLI home 参数快照，关节侧分别为 `[80,150,130,150,120,30]` / `[1.5,3.5,2.5,1.5,1.5,1.5]`。到位后持续保持零位，重复回零或负载切换拒绝；可靠支撑后可通过原失能流程结束持位。跟踪超限、超时、反馈或力矩异常锁停。夹爪保持普通重力模式行为，不命令开合。`0x88` 状态值 0=空闲、1=执行中、2=实际到位保持、3=跟踪超限、4=超时、5=反馈或命令异常。查询 `0x10` 不替代 `0x08`/`0x0D` 保活。

已保存一次无线串口静止采集的 XOUT−P_M 候选差值（`app/config.c`）。未通过本次自动检查时诊断查询使用候选值，验证成功时使用本次 RAM 桥接；旧 `0x08` 位置模式状态的含义保持不变。候选坐标不能用于真机重力使能。

保留有效串口帧看门狗（源码 `COMM_MS=1000`）；按键使能前及运行中，主机每 200 ms 查询一次状态（`0x08` 或 `0x0D`），不需要发送使能或力矩。旧 `0x08` 状态帧格式不变。修改 URDF 或 CLI 参数后需执行 `python3 tools/generate_gravity.py` 和 `python3 tools/generate_ros_config.py`，重新对拍及构建，固件不在线读取 YAML。

离线验证：`make test`、`make -j4`、`python3 tools/generate_ros_config.py --check`，以及加载 ROS Jazzy 环境后运行 `python3 tests/check_gravity_model.py`。对拍覆盖 3,108 个样本，最大绝对误差约 3.45×10⁻⁶ N·m；主机测试覆盖标定拒绝、显式使能、KEY 启动释放/消抖/长按/防重复/计时回绕、负载切换和通信超时。未测板上 500 Hz 时序或机械安全性。

## 历史 UART 版本记录

> 当前：USART1 AF7，PB7 RX / PA9 TX，115200 8N1。临时2Hz主动广播已移出板级调用和固件链接，恢复GET_STATUS→同序号STATUS+ACK；诊断源码仅保留host回归。本轮未烧录。此前同接线诊断固件已经验证一次完整双向查询往返，但稳定性及新版上机仍待复测。

目标：大疆 RoboMaster C 板 STM32F407IGH6，**唯一控制输入 USART1：PA9 TX / PB7 RX，AF7，115200 8N1，无流控**，七轴达妙 POS-VEL。接主机TX→PB7、主机RX←PA9、共地；3.3V TTL，不接RS232电平，不推断4Pin供电脚电压/顺序，不把5V接信号。不并发初始化或链接USB。**没有 MIT 控制、没有重力补偿、没有自动使能；此次修改没有烧录或真机 I/O。**

USB已验证零位版本先完整备份并校验：[归档](</home/ubuntu-24-04/Desktop/llq/backups/llq_usb_zero_verified_20261216_033042.tar.gz>)，SHA-256 `87576480652865ddb9dc61f6151ace1b8eb40692f37a11ecfc9ad4a5050f1bf7`。软件零位已采集并在USB版本实测七轴0 healthy；本次保持配置逐字节不变，不代表传动/方向/机械限位已完成标定。此前USART1诊断版已记录PB7收到6字节查询、CRC正确计数增加、电脑收到同序号STATUS及ACK，证据见[接收路径报告](<../reports/follower_uart_rx_probe_20261216_035459.json>)；查询应答整理版尚未烧录，不宣称稳定性已验证。USB源码/回调测试仅保留作历史独立回归，不进入当前固件。

## 构建和已执行验证

```sh
make test       # GCC host，AddressSanitizer + UndefinedBehaviorSanitizer
make -j4       # 真实 arm-none-eabi-gcc 13.2.1 Cortex-M4F hard-float
```

输出 [ELF](build/follower.elf)、[BIN](build/follower.bin)、[链接映射](build/follower.map)。最终尺寸以 `arm-none-eabi-size build/follower.elf` 为准（当前 text=12484，data=12，bss=7636）。这是可链接的真实 ARM 固件，不是占位文件。仅编译测试，不提供自动 flash 目标。ST HAL 原代码有 unused Banks 参数告警；nosys/newlib 对未使用文件 I/O 报 stub 警告，不影响当前UART实现。

[主机测试](tests/test.c)覆盖 CRC 已知向量、上电禁用、disabled 状态轮询、两阶段 enable、enable 超时/取消、位置限速、NaN/越界/未知flags拒绝、ESTOP冻结且继续保持、反馈丢失失能、reset不自动跟随、通信/目标 watchdog、TX失败、毫秒计数回绕。父项目另执行真实 C 输出与 Python protocol 的 cross-language 对拍；本工程不修改 ROS。

历史 [USB callback测试](tests/test_usb.c)直接编译实际[bsp/usb_cdc.c](bsp/usb_cdc.c)，只替换ST硬件API边界；覆盖分片帧、ISR不parse、status/ACK顺序、TX busy/complete/100ms backpressure、断连重连清旧帧、reset保持disabled、RX/TX overflow、startup无连接、suspend保留in-flight缓冲。保留[历史USB身份检查](tests/check_usb_wiring.py)确认FS pins、VID/PID与完整96-bit UID。当前[UART测试](tests/test_uart.c)直接编译实际stream的有界IRQ seam，覆盖分片/ISR不解析、STATUS/ACK顺序、整帧复制及2048B环绕、RX/TX overflow、error清parser、100ms边界及tick回绕、空闲无host和PRIMASK恢复；[当前静态检查](tests/check_uart_wiring.py)确认实际板级IRQ/AF7/115200/8N1及make展开SRC无USB/PCD。没有把mock测试当成USB枚举实测。

## 板级来源及确认

只读参考 `/home/ubuntu-24-04/Desktop/igh6_jxb` 的 GLOSSARY、全部现有 ADR、UART、HAL MSP、main 时钟以及链接脚本；协议编码复用只读 `/home/ubuntu-24-04/ck/dual_arm_teleop/follower_fw` 的 serial_protocol 实现。ST CMSIS/HAL/startup/system/linker 自参考复制到本工程 vendor，构建无需参考目录。原 vendor 文件保留 ST 版权声明。参考六轴重力模型、传动比和自动使能行为**不采用**。

[板级实现](bsp/board.c)：

- HSE=12 MHz，PLL M=6/N=168/P=2/Q=7；SYSCLK=168 MHz、APB1=42 MHz、APB2=84 MHz。
- **唯一控制输入：USART1 PA9 TX / PB7 RX，AF7，115200 8N1**。APB2=84MHz，BRR按时钟取整；无RTS/CTS。TXE/RXNE中断，不轮询等待。USB/PCD不链接、不初始化，PA11/PA12不作控制。PLL Q=7保留不改变既有时钟和CAN控制周期。
- **历史USB（当前不使用）**：VID/PID **cafe:4001**，product/config/interface均为 **LLQ7Follower**，serial为芯片完整96-bit UID的24位大写十六进制（不采用Cube丢信息的UID相加算法）。只读核对llq主机`link.py`：usb_cdc恰好接受此ID且必须显式port，拒绝leader `2e88:4603`。这只是本工程约定，不是USB-IF全局唯一分配声明；同时连接多个同ID设备仍必须明确选唯一UID的by-id路径。
- **历史USB（当前不使用）**：参考的VBUS sensing禁用设置保留，不假设PA9接VBUS。拔线由FS suspend/reset/deinit/disconnect事件停止；物理板接线与实际事件必须上机验证，不能宣称已确认VBUS检测。USB suspend同样fail-closed，不自动恢复运动。
- CAN1 PD0 RX/PD1 TX；CAN2 PB5 RX/PB6 TX，AF9，经典 CAN 1 Mbps（42 MHz /3 /(1+10+3)）。CAN1先初始化；滤波器0与14、共享分界14。硬件接受后软件同时检查 bus、Master ID、payload低4位motor ID、标准数据帧及DLC8。
- 固定500 Hz控制，独立于UART target频率。CAN1每周期4轴请求+应答最坏约54%总线占用，避免参考三轴1kHz方案直接扩到四轴。每路63帧可用软件队列，4轴不会因只有3个硬邮箱而丢第4轴。每bus仅一个in-flight帧，保持FIFO顺序，避免旧目标ALST重试落到新目标之后；双bus独立推进。硬件AutoRetransmission仍关闭，仅纯ALST可软件有界重试；TERR、未知完成、超龄、bus-off、RX FIFO overflow均锁停并尝试FD。单in-flight对实际500Hz吞吐的影响尚需实机验证，不能以host测试保证时序。
- 清停先取消软件队列与活动邮箱，防旧motion在FD之后发出；锁存传输故障不会每轮clear重启FD而饿死发送。但物理断线、bus-off不能保证FD送达，必须有电机自身通信超时与外部急停/机械支撑。

## 电机及映射

[唯一配置表](app/config.c)，编号从0起：

| 轴 | 电机 | CAN | 电机ID | Master ID | P_MAX | V_MAX | T_MAX |
|---|---|---|---|---|---|---|---|
|0|4310|1|1|0x11|12.5664|30|10|
|1|8009|1|2|0x12|12.5664|45|54|
|2|4340|1|3|0x13|12.5664|10|28|
|3|4340|1|4|0x14|12.5664|10|28|
|4|4340|2|5|0x15|12.5664|10|28|
|5|4310|2|6|0x16|12.5664|30|10|
|6|4310|2|7|0x17|12.5664|30|10|

CAN1 IDs1..4 / CAN2 IDs5..7 为用户最终确认接线。配置仅声明预期，不会写电机寄存器；电机控制模式、CAN速率、Master和P/V/T寄存器必须匹配。

POS-VEL命令及FC/FD特殊帧一律 `0x100 + motorID`。运动数据是 `<float32 position_motor, float32 speed_motor>`。不发送MIT帧、不发零点FE、不写offset寄存器。

**仅采集软件零偏，整体标定未完成**：2026-12-16按用户确认的URDF姿态采集40帧新鲜失能反馈，offset已写入[配置表](<app/config.c>)，证据与备份见[零位记录](<../backups/leader_config_history_20261222/follower.zero_20261216_032433.json>)。该零偏已在USB已验证版本实测七轴0 healthy（历史报告032809）；当前UART版仍待单独烧录验证。ratio=1、direction=+1、qmin=-3/qmax=3 rad仍为未验证占位，不代表真实减速比、方向或机械限位。speed=.25 rad/s为固件上限，父端可再限到.05。没有“人工勾选commissioned才允许运行”门禁；上电disabled+显式enable+数值与反馈检查仍强制。status flags bit3持续表示未标定提醒。

```text
q_motor = direction * ratio * (q_joint - offset)
q_joint = q_motor / (direction * ratio) + offset
tau_joint = direction * ratio * tau_motor
```

不能据六轴参考或电机内置减速级推断外部传动比。首次上机前必须机械支撑、核实关节限位/方向/offset、模式以及电机自身超时策略。

## 当前UART协议与父端约定

与 llq 现有 Python protocol/link 字节布局兼容，纯逻辑接口见 [follower.h](app/follower.h)。

```text
AA cmd seq len payload CRC16_LO CRC16_HI
CRC16-CCITT-FALSE(initFFFF, poly1021)，覆盖cmd/seq/len/payload，不含AA。
最大payload120。合法帧才进入命令逻辑。
```

| cmd | payload | 行为 |
|---|---|---|
|1 target|`00 + <7f>`（29B）|关节rad，全7轴一起验证后接受；NaN/Inf/范围外/非零flags拒绝，无绕过限速标志|
|2 enable|空或`7f`|仅全7轴，partial NACK；ACK延迟至两阶段完成，最长240ms，失败NACK并FD|
|3 disable|空或mask(01..7f)|空=全部；可partial；取消pending enable|
|6 ESTOP|空|锁存STOPPED，冻结当前反馈位置，条件允许持续保持，否则FD|
|7 reset|空|FD全部、清停进入DISABLED，清旧目标，不自动enable/follow|
|8 status|空|响应STATUS并ACK，同请求seq；不额外主动广播status|

响应ACK=82/NACK=83，payload固定`[原cmd,code]`：0成功、1长度错误、2参数/反馈/enable超时、3未知命令、4状态错误。

STATUS=81，payload**66B**：`state:u8, stop_reason:u8, flags:u8`，随后7组 `<i32 position_urad, i16 velocity_centi_rad_s, i16 torque_centi_Nm, i8 temperature_C>`。温度取MOS/rotor较高者并截到127。state=0 disabled/1 hold/2tracking/3stopped；reason=0none/1estop/2targetWD/3commWD/4motor或transportfault。flagsbit0=任一feedback未fresh、非0/1错误状态或越界；bit3=未标定。旧值位置仍可在status看到，但bit0禁止把无反馈的零值当健康。

协议无重发/防重放令牌/源认证；CRC只检测误码。目标仅在HOLD/TRACKING接受。旧目标不跨reset保留。帧未带电机源timestamp，主机接收时间不是电机采样时间，flags与固件80ms检查不可省略。

仅由GET_STATUS取状态。115200是真实UART波特率；仅接收完整合法协议帧才刷新原有通信watchdog，串口电平/错误IRQ不刷新。不存在DTR/USB控制请求使能。

[UART stream](bsp/uart_stream.c)在USART1 IRQ每次至多接收1字节到512B RX环形队列（511B可用），每次至多发送1字节；IRQ无parser/CAN/等待循环。主循环每轮至多128字节进入**同一个原有parser**。PE/FE/NE/ORE先SR后DR清除，丢弃错误字节并置故障；RX overflow/errors在解析排队enable之前故障、清RX/TX和parser、锁停FD。之后必须显式reset再走两阶段enable。

TX整帧原子复制进2048B队列（2047B可用），调用者栈缓冲可立即改动；TXEIE仅在复制后启用，IRQ见TXE才写DR并回收1字节，空时关闭TXEIE，不等待硬件、不使用易悬空的异步指针。TX满或发送故障fail-closed；有待发送数据且连续**>=100ms**无TXE进展时主循环锁停；空闲TX不上电误fault，无host不主动发送serial数据。PRIMASK临界区恢复原值。该100ms保护依赖主循环service，原有>20ms控制调度保护不变。TXE进展不是物理对端接收确认。

UART无法像USB报告拔线/重连；主机存在/链路健康仍依赖300ms targetWD、400ms commWD，80ms feedback保护不变。主机可沿用父项目wireless_uart profile，但必须明确实际adapter串口与115200；不再使用usb_cdc profile或将板载USB当控制输入。串口恢复不自动enable，传输故障后必须显式reset。详见父项目[4Pin串口说明](../docs/history/从臂4Pin串口.md)。

## 安全状态机与边界

- 上电只发FD；disabled每20ms发送SDK `refresh_motor_status`形式的非运动请求：CAN `0x7ff`，payload `[ID_L,ID_H,CC,0,0,0,0,0]`。依据只读参考 dm4310_mit_brief 第71行（SDK-only，手册表未列）。**不同驱动固件是否支持必须实测**；不支持则无反馈、flagsbit0、enable失败，不用POSVEL零位置冒充探测。
- enable：FD且清旧seen → 收齐80ms内err0反馈 → 先预装当前位置POSVEL，再FC → 收齐新的err1反馈 → 锚定实际位置，stateHOLD，ACK。240ms总超时FD/NACK。预装与FC经FIFO排序，非原子；驱动跨FC是否保留预装目标、FC反馈响应行为未上机验证，**不能保证无瞬态动作**。机械支撑与逐轴受控验证必需。
- 控制每2ms最多推进speed*.002；SET_TARGET只更新goal，不按包数推进；即使主机快发也不能突破限速。调度超20ms则disable，不补跑造成大跳。
- target超过300ms：STOPPED(reason2)，冻结当前反馈位置，不继续追旧goal；有效通信超过400ms：同理reason3。CRC坏、未知或非法payload不会喂通信watchdog。
- ESTOP(reason1)同样锁存冻结。STOP后仍每2ms发固定POSVEL目标，不以持续新feedback拖动冻结目标。
- 任一enabled反馈超过80ms、err!=1、反馈越界、发送失败：锁停并尝试FD全部。保持只是位置模式保持，不是经过验证的安全制动、重力补偿或可保证的防坠落措施。
- reset只disabled；再次运动必须重新显式enable并重新收齐反馈。故障条件持续时会再次锁停。CAN物理故障下FD可能无法送达；绝不能以本软件替代硬件急停、电源切断和支撑。

## CAN TX调度与首次故障证据

[CAN TX深模块](app/can_tx.c)通过[小接口与固定诊断ABI](app/can_tx.h)接真实[板级HAL adapters](bsp/board.c)，[host回归](tests/test_can_tx.c)直接编译同一调度实现，替换的仅为寄存器/提交/清完成/取消硬件动作，不是另一套调度模型。覆盖ALST→同frame→TXOK、反复ALST保留原age、最多3次重试、TERR优先于ALST、unknown完成、延迟abort completion隔离新frame、取消超时、4轴FIFO顺序、USB长初始化和tick回绕。

- RQCP+纯ALST不是TXOK，也不立即当成传输故障：允许**同一个frame最多3次软件重排**，始终沿用最初enqueue的HAL tick。排队、in-flight、取消等待任一原始age>10ms即fault；TERR（即使同时ALST）、unknown/矛盾完成、submit失败直接fault，不无限重发、不扩大deadline。
- clear先丢软件队列、取消活动所有权并请求硬件abort；保留独立cancelling隔离，直到旧RQCP已W1C确认才允许该bus新frame。旧abort完成不计TXOK、不误判新frame。取消等待也受原frame 10ms年龄约束。实际CAN出线先后与abort边界仍需真机验证；已上总线的帧无法撤回。
- 启动顺序明确为`uart_stream_init → board/HAL init → can_tx_init → uart_init → follower_init(HAL_GetTick())`。UART IRQ只操作已初始化stream，不访问未初始化follower；只有主循环service才parse。FD在全部硬件初始化完成后排队，enqueue和service年龄仍用真实HAL tick，而不是follower缓存now。不改变CAN深模块、安全core和协议。
- RAM全局`volatile can_diagnostics`，首次fault结构magic=`0x43414e46`、version=1（全部uint32_t），在**清TSR/清队列/transport_fault之前**记录source、reason、bus、mailbox、原始TSR/ESR、age/time、seen/enabled、active/queued masks；magic最后提交，之后首次记录直到reset不再覆盖。另有CAN1/2最新TSR/ESR/RF0R、ALST次数、软件retry次数、TXOK、fault与cancel计数、最近reason。RAM掉电丢失，不是flash故障日志；非CAN的UART安全故障仍按既有stream路径锁停，本记录不冒充所有fault的全局记录。

既有“1/3/5/7约11ms反馈然后tx_fault、2/4/6未seen、当下两路ESR=0”的历史观测**不能证明ALST**，因为旧逻辑清除了历史完成证据。本改动修复可证的无TXOK粗分类与启动候选时间窗，实际根因应以今后首次fault raw寄存器和counter核实。任何故障都不会自动enable。

## UART 首次故障只读诊断（v1，尚未烧录）

本次仅增加可观测性，**没有放宽保护、没有自动恢复或自动使能**。此前无线双向已通，但10–20秒测试出现state=3/reason=4/tx_fault，CAN诊断first.magic=0且fault计数=0；这只令UART成为待核实候选，**现场原因仍未知，不证明UART有错**。本轮未连接真机、未打开串口、未烧录；新RAM诊断只能在以后经用户确认烧录后提供新证据。

固定ABI见[头文件](<bsp/uart_stream.h>)，实际实现见[stream](<bsp/uart_stream.c>)。全局`volatile uart_diagnostics`是全`uint32_t`、目标小端、164B/41words：头部version/size_bytes（2words），first（24words/96B），live counts（10words），live parser good/bad/overflow/service_ms及latest_error_sr（5words）。构建有sizeof静态断言。当前ELF符号地址`0x20000ac0`、size=`0xa4`，**不可硬编码跨构建地址**，父端STLINK只读工具应从配套ELF解析symbol。只读RAM；不要为了观察而组合读取USART SR/DR（这会清错误上下文）。

- first字段依次为magic、version、source、reason、time_ms、sr、sr_valid、rx_occupancy、tx_occupancy、progress_ms；然后10个counter；最后crc_good、crc_bad、parser_overflow、parser_service_ms。magic=`0x55415246`，version=1。SR仅RX/error IRQ真实快照有效；send/service故障sr=0且sr_valid=0，不能把0解释为当时硬件无错误。
- source：1=RX IRQ，2=error IRQ，3=send，4=main service。reason：1=PE，2=FE，3=NE，4=ORE，5=RX满，6=TX满，7=TX连续100ms无进展。多错误SR优先PE→FE→NE→ORE作为单一reason，**所有置位错误分别计数，不代表其余错误不存在**。
- 每组counter依次为rx_total、tx_total、pe、fe、ne、ore、rx_full、tx_full、tx_stall、fault_count。rx_total统计RX seam调用（含故障后丢弃）及error seam事件，不是合法命令数；tx_total仅表示已交给TXE硬件adapter的字节，不代表对端已收到。每个真实error seam调用计一次fault（同时多bit不重复计总fault）；RX/TX满及stall仅在触发新pending故障时计数，pending时拒绝send/丢弃RX不再重复计队列满。所有counter按uint32模2^32回绕。
- IRQ不读app/parser：在清队列前保存首个source/reason/真实SR/time、RX/TX占用、最后TX进展时间和当时counter，先claim pending。主service补parser计数及明确的`parser_service_ms`，**CRC/overflow是主service时刻，不是ISR故障瞬间**；magic最后写入，magic=0时整条first尚未提交，不应当成完整记录。后续故障、显式协议reset均不能覆盖first（本次启动内immutable）；只有stream初始化/MCU重启会清诊断，RAM掉电不保留。
- 队列仍RX512（511可用）、TX2048（2047可用），每轮parser仍最多128B；RX错误/满及TX满/stall仍先丢队列、清parser再transport_fault锁停，排队enable不能跨过故障。原显式reset→disabled→重新两阶段enable路径不变，所有watchdog和CAN保护不变。

[实际host seam回归](<tests/test_uart.c>)直接编译stream与原follower/parser，ASan+UBSan覆盖各PE/FE/NE/ORE、组合SR、pending时magic=0、main magic-last提交、清队列前occupancy/计数、parser主service时间标记、first跨后续故障/显式reset不被覆盖、RX/TX overflow、100ms边界及tick回绕、counter回绕、CRC good/bad/length overflow，以及既有有界预算/响应次序/PRIMASK测试。`make test`与真实ARM构建均通过；这些测试不等价于无线稳定性或机械安全验证。

## 未做与限制

本次UART改动未烧录、未打开串口、未发CAN；未验证4Pin实物脚序/电压、UART与无线透传吞吐、振荡器实物频率、CAN收发器、终端电阻、实际电机寄存器及FC/FD语义。USB历史验证不能替代当前UART验证。软件offset已采集并验证；尚未校准七轴传动、方向、真实机械限位；未实现重力模型、MIT力矩控制、在线参数写入、持久配置、硬件IWDG或安全认证。主机mock测试不能证明机械安全。
