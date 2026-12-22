# 七轴 1:1 从臂：大疆 C 板无线 POSVEL 使用手册（历史版本）——已删除

> **2026-12-22：本文描述的 `mirror_node` / `mirror.wireless.yaml` 路径已删除，命令不再可用。当前无线联调使用 `follower_fw/tools/gravity_follow.py`。**

> 本文保留早期无线版本设计。后续已通过[USB](<从臂USB直连.md>)完成七轴反馈与软件零位验证并备份，当前源码再改回[4Pin USART6](<从臂4Pin串口.md>)，请以最新4Pin说明为准。早期无线查询未收到回复；零位是在USB连通后完成。下文“本次未烧录”描述最初实现阶段，不是后续调试总记录。

> 本文对应 `llq` 内新建的七轴从臂固件和 ROS 镜像适配，不是旧 `ck` follower。只读参考为 `/home/ubuntu-24-04/Desktop/igh6_jxb`。本次工作不烧录、不打开真实串口、不发送真实 CAN、不驱动电机。无线模块具体型号未知，**无线链路尚未实测，不能据本文宣称整机已可安全运行**。
>
> 本文区分“源码中已实现”和“硬件已验证”：前者不代表后者。以下服务命令仅供具备校准、支撑、独立急停和合格无线链路条件的操作者后续使用；本次没有执行这些真机命令。未校准状态是明确警告，不存在本文另设的 `calibration_confirmed` 软件开关。

## 1. 架构与职责边界

```text
七轴主臂 → 主臂 ROS 驱动（重力模式、关节坐标）
       → mirror_node（映射、反馈新鲜度门禁、对齐、限速、STOP 锁存）
       → PC 端无线串口 → 逐飞无线模块 ⇄ 空口 ⇄ 从臂端无线模块
       → 大疆 C 板 USART6（PG14 TX / PG9 RX）→ 500 Hz 非阻塞 CAN 调度 → 七个电机 POSVEL
```

- 从臂 MCU：大疆 C 板 **STM32F407IGH6**。
- C 板不运行 Pinocchio；不在从臂上复制主臂重力补偿计算。
- 从臂只用电机 **POSVEL** 模式，由电机内部执行位置/速度控制。**不能同时叠加主臂 MIT 控制帧、MIT 力矩、MIT Kp/Kd**。
- 主臂关节角已经是主臂驱动输出的关节坐标，不应再次套一遍主臂电机零偏。
- 七轴 1:1 指机构对应关系，不代表电机接线方向、减速比、机械零位、限位已经确认。

## 2. 接线与电气前置检查

### 2.1 用户确认的4Pin接口：USART6

| C 板端 | MCU 复用 | 连接无线模块 |
|---|---|---|
| 4Pin TX | PG14 / AF8 / USART6_TX | 模块 RX |
| 4Pin RX | PG9 / AF8 / USART6_RX | 模块 TX |
| GND | 共地 | 模块 GND |

UART 参数为 **115200 baud、8 数据位、无校验、1 停止位（8N1）**。2026-12-16按用户实际接线由参考UART1 PA9/PB7改为USART6 PG14/PG9；原UART1不再用于无线。接口物理针序和电源脚不得仅凭4Pin外观推断。

**不得假设信号或供电可用 5 V。** 先确认实际模块型号、供电额定值、UART 输出高电平、输入容限及实际4Pin接口定义。MCU 逻辑为 3.3 V 域；是否需要电平转换须由具体模块资料及测量决定。禁止把 RS-232 电平或未知 5 V TX 直接接 PG9。不要凭连接器外观猜测供电脚序；未确认时只标识 TX/RX/GND，不接未知电源。

### 2.2 CAN 拓扑与电机表

两路 CAN 均为 **1 Mbps**；按独立总线检查 CANH/CANL、共地、总线两端终端电阻、线长及屏蔽。不能把 CAN1 与 CAN2 当成一条总线。

| 关节索引 | 电机 | CAN 总线 | 电机 ID | Master ID | P_MAX (rad) | V_MAX (rad/s) | T_MAX (N·m) | POSVEL 标准帧 ID |
|---|---|---|---|---|---:|---:|---:|---|
| j0 | DM4310 | CAN1 | 1 | 0x11 | 12.5664 | 30 | 10 | 0x101 |
| j1 | DM8009 | CAN1 | 2 | 0x12 | 12.5664 | 45 | 54 | 0x102 |
| j2 | DM4340 | CAN1 | 3 | 0x13 | 12.5664 | 10 | 28 | 0x103 |
| j3 | DM4340 | CAN1 | 4 | 0x14 | 12.5664 | 10 | 28 | 0x104 |
| j4 | DM4340 | CAN2 | 5 | 0x15 | 12.5664 | 10 | 28 | 0x105 |
| j5 | DM4310 | CAN2 | 6 | 0x16 | 12.5664 | 30 | 10 | 0x106 |
| j6 | DM4310 | CAN2 | 7 | 0x17 | 12.5664 | 30 | 10 | 0x107 |

P/V/T 是电机协议的量程，不是允许机械动作的安全限值；全部 P_MAX 为 12.5664，不可沿用其它量程的反馈解码。电机实际存储的 ID、Master ID、CAN 速率和工作模式必须另行确认。

### 2.3 POSVEL 帧

- 标准 CAN ID：`0x100 + motor_id`，DLC=8。
- 数据字节 0..3：小端 IEEE-754 float32 **电机位置 rad**。
- 数据字节 4..7：小端 IEEE-754 float32 **速度 rad/s**；不是 RPM，也不是 MIT 压缩字段。
- 电机反馈按该型号的 P/V/T 量程解码，再转换到关节坐标。
- 500 Hz 指 C 板本地控制节拍，不是要求无线发送 500 Hz。无线目标由 PC 限速后发送，本地向目标平滑推进。
- CAN1 有四个电机而 bxCAN 仅有三个发送邮箱。因此必须使用非阻塞软件队列，由主循环轮询邮箱空闲状态继续排空；不得连续发四帧后把第四帧丢掉，也不得为等邮箱阻塞控制周期。队列故障必须进入安全处理，不能悄悄忽略。

## 3. 校准：1:1 结构不是已校准

应区分两个坐标变换：

1. ROS 主从映射：`q_follower_joint = mirror_sign × q_leader_joint + mirror_offset`。
2. C 板关节到电机：`q_motor = direction × ratio × (q_joint - offset)`。

这里 `ratio` 为电机角/关节角，`direction` 为 ±1；逆变换与速度换算必须一致。主从的 `mirror_offset` 与从臂电机的 `offset` 不是同一个零位参数。

新固件配置的 `ratio=1`、`direction=+1`、`offset=0` 是**未校准占位**，不是七轴实测结果；默认 ±3 rad 也只是占位软件边界，不代表机械安全行程。不能只因“1:1”就去掉这一门禁。必须逐轴确认：

- 电机 ID/总线/型号与机械轴一一对应；
- 正方向、真实传动比、机械零位与电机反馈零位；
- 关节安全上下限、线缆卷绕、碰撞、重力负载与制动/支撑策略；
- ROS 映射与固件映射组合后只有预期的一次方向/偏置变换。

**禁止套用六轴参考的 direction、ratio、offset、限位或标定数据。** 本文没有给出七轴标定结论。首次验证应在人工支撑/独立急停条件下逐轴低速完成，记录每轴结果；标定完成之前不应执行 enable/follow。

## 4. 无线吞吐与新鲜度门禁

参考链路空口曾测得约 **680 B/s**，这不是新系统无线实测值，且明显不足本任务的完整遥操作。UART 配为 115200 只代表串口速率，不能证明空口同样快。

当前完整 STATUS 载荷为 **66 字节**，协议另有 6 字节封装，即一帧 72 字节。20 Hz STATUS 单是上行就约 `72 × 20 = 1440 B/s`。SET_TARGET 包括 1 字节模式和七个 float32，共 29 字节载荷、35 字节整帧，50 Hz 下行约 `35 × 50 = 1750 B/s`。还须计入 GET_STATUS、ACK、使能/停止指令与重同步开销。

因此至少应验证 **5 KB/s 可用吞吐预算**，同时核查双向能力、突发延迟、抖动、丢包、重连、模块半双工/缓存行为。115200 8N1 的有线理论上限约 11520 B/s，不是可用空口吞吐保证。若模块只有 680 B/s，必须更换/正确配置模块或证明新的链路能力，不能靠降低安全标准凑合运行。

ROS 从臂反馈新鲜度要求为 **≤0.2 s**，主臂反馈也有独立新鲜度检查。计时只可由真正收到的新 STATUS 更新，不能靠轮询、重发旧状态或 ACK 刷新。不要放宽 0.2 s，不要关闭 STOP，不要把降 STATUS 频率当作绕过吞吐不足的办法。即使平均吞吐合格，排队延迟超过新鲜度要求仍应拒绝使能/锁存停止。

## 5. 固件状态与安全行为

已交叉核对 [follower.c](../../follower_fw/app/follower.c)、[follower.h](../../follower_fw/app/follower.h)、[config.c](../../follower_fw/app/config.c)；原 ROS 侧 `node.py`/`link.py` 已随镜像包删除，链路层迁到 `leader_ws/tools/llq_wire/link.py`（只读探测）。按当前新固件实际实现：

- 上电状态为 `DISABLED(0)`，主动发送失能指令；不会自动 enable。
- `ENABLE` 是异步过程：先失能并等待新反馈，锚定当前位置，再发 POSVEL 使能并等待 enabled 反馈；完成后进入 `HOLD(1)`。总使能等待上限 240 ms。未完成不能把服务“已提交”理解为已使能。
- 有效目标使状态进入 `ACTIVE(2)`。有效目标必须为七个有限关节角，在固件限位与换算后的电机量程内。
- `ESTOP` 锁存 `STOPPED(3)`，reason=1；运动目标断流超过 300 ms 锁存 reason=2；有效通信断流超过 400 ms 锁存 reason=3。GET_STATUS 可维持通信，但**不能**刷新目标 watchdog。
- STOP 会先清除在途/排队运动命令，以当时测得的关节位置冻结目标。若已使能轴的反馈新鲜且电机状态健康，继续发冻结位置的 POSVEL；这不是断电，也不是已证明的机械制动。
- 电机反馈超过 80 ms、错误状态、CAN/UART 队列或发送故障、已使能时控制节拍滞后超过 20 ms，进入 reason=4，清队列并尽力失能。停止后的反馈若恶化也会失能。**失能可能失去支撑、导致重力下坠，须有独立防坠措施。**
- `DISABLE` 取消待完成使能并清发送队列；不是 STOP 锁存的解除授权。`RESET_STOP` 清锁存后回 disabled，不会恢复旧目标，也不会自动 enable/follow。
- STATUS 只在 GET_STATUS 请求后返回，并回显其 seq；没有周期 STATUS 洪泛。失能轴每 20 ms 发送电机反馈查询，以便在不使能的情况下取得位置。STATUS flags bit0 表示至少一轴反馈未到/超过 80 ms、电机错误或反馈角越界，ROS 不将其视为健康；bit3（0x08）是未校准提示，不是已经校准的证据，也不是额外人工确认开关。

ROS 端 `follow=false` 不是普通暂停：会锁存 STOP 并尽力发 ESTOP。`estop`、输入故障、反馈超时、NACK、控制 ACK 超时、程序退出均走停止路径。控制事务按 `(seq,cmd)` 匹配，500 ms 超时，**不自动重试使能/复位**。ROS reset 需要 ACK 和随后收到的新健康 STATUS，不能只看服务返回成功。reason=4 不是一般复位候选，应先排查硬件/队列故障，不能通过循环 reset 绕过。

无线丢链时 PC 的 ESTOP 可能根本送不到 C 板；最终依赖本地 watchdog 和电机反馈检查。软件 STOP 不是独立硬件急停，也不能保证断电后的保持力。

## 6. ROS 无线服务流程

### 6.1 配置与身份识别

原无线配置 `mirror.wireless.yaml` 已删除（当前主机为 `follower_fw/tools/gravity_follow.py`），原关键项如下：

| 参数 | 配置值 | 含义 |
|---|---|---|
| `mock` | `false` | 真实链路；不是仿真 |
| `follower_transport` | `wireless_uart` | 不要求无线 USB 转串口具有从臂 CDC VID/PID |
| `follower_port` | 空，须显式覆盖 | 不猜测端口，不扫描后自动控制 |
| `follower_baud` | 115200 | UART 8N1 |
| `follower_target_hz` / `follower_status_hz` | 10 / 10 Hz | 无线保守调度，非 50/20 Hz 默认组合 |
| `hold_joints` | `[]` | 七轴全部参与；不同于旧 profile 的部分轴保持 |
| `max_velocity` / `max_step` | 0.05 rad/s / 0.005 rad | 10 Hz 目标对应每次最多 0.005 rad |
| `leader_timeout` / `follower_timeout` | 0.2 / 0.2 s | 不因无线而放宽 |
| `align_tolerance` / `align_timeout` | 0.03 rad / 30 s | 先 ALIGNING，达到真实反馈条件后 FOLLOWING |

10/10 Hz 时 STATUS+目标本体仍约 1070 B/s，尚未计请求/ACK；680 B/s 仍不足。选 10 Hz 不代表慢模块已合格，仍须满足前述吞吐与延迟验收。

无线模式拒绝主臂 USB `2e88:4603`，按设备身份加进程锁并独占串口；路径别名不能绕过锁。上电先进行 GET_STATUS 协议握手：必须收到匹配请求 seq、CRC/长度/字段合法的 STATUS 才允许任何改变状态的指令，ACK 本身不是身份证据；握手约 1 s 超时。它是协议识别，**不是加密身份认证**。USB CDC 模式继续校验从臂 `cafe:4001`，不应删除旧保护来迁就无线串口。

### 6.2 只启动镜像节点（主臂已由操作者另行启动）

先完成工作区正常构建并 source ROS 与工作区环境；如只改源文件却未重建/重新 source，运行的可能仍是旧安装版本。

```bash
cd /home/ubuntu-24-04/Desktop/llq
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# 下列是占位，须替换成已经人工确认的无线模块串口，不能照抄。
RADIO_PORT='/dev/serial/by-id/REPLACE_WITH_CONFIRMED_RADIO'
ros2 run dual_arm_teleop mirror_node --ros-args \
  --params-file src/dual_arm_bringup/config/mirror.wireless.yaml \
  -p follower_port:="$RADIO_PORT"
```

若使用全系统 launch，真实入口是 `ros2 launch dual_arm_bringup teleop.launch.py`，其已有参数为 `profile`（主臂实际已配置文件）、`mirror_profile`、`follower_port`。必须显式传入无线 mirror_profile；默认仍是旧 mirror profile。默认主臂未调试配置不是已标定硬件配置，本文不提供虚构的可运行主臂 profile。

### 6.3 观测、显式使能、跟随及停止

以下均是**后续真机操作命令**，不是本次验证已执行的记录。主臂必须提供时间戳/关节名一致的七轴 `/leader/joint_states` 和 `/leader/status`，处于健康 `gravity` 模式；仅有位置话题不够。

```bash
# 先观测，确认 healthy、新反馈和实际关节位置
ros2 topic echo /teleop/state
ros2 topic echo /follower/joint_states

# 停止锁存需先排除原因，再申请复位（正常无锁存启动不必盲目执行）
ros2 service call /mirror_node/reset std_srvs/srv/Trigger '{}'
# 明确使能；只表示控制已提交，继续核实 ACK/STATUS
ros2 service call /mirror_node/enable std_srvs/srv/SetBool '{data: true}'
# 确认 enabled HOLD 且健康后，显式开始对齐及跟随
ros2 service call /mirror_node/follow std_srvs/srv/SetBool '{data: true}'

# 任一停止入口都会锁存 STOP，不会自动恢复
ros2 service call /mirror_node/follow std_srvs/srv/SetBool '{data: false}'
ros2 service call /mirror_node/estop std_srvs/srv/Trigger '{}'
# 单独请求失能；须先考虑重力下坠风险
ros2 service call /mirror_node/enable std_srvs/srv/SetBool '{data: false}'
```

健康反馈未建立时 enable/follow 会被拒绝；STOP 后必须显式复位并重新 enable/follow，不能只重启发送目标。复位服务返回“submitted”不等于完成，必须等待新状态。无线身份握手未通过时连 ESTOP 都不向未知设备发送，不能把对错误端口的“停止”调用视为已控制真实从臂。

## 7. 离线检查、验收与限制

固件的 [Makefile](../../follower_fw/Makefile) 提供以下离线构建/测试入口（不包含烧录步骤）：

```bash
cd /home/ubuntu-24-04/Desktop/llq/follower_fw
make test   # 本机 C 逻辑测试，使用 gcc + ASan/UBSan
make        # ARM Cortex-M4 固件，依赖 arm-none-eabi-gcc/newlib
```

构建目标为 `build/follower.elf` 和 `build/follower.bin`。构建成功不等于硬件或空口验证通过；本手册不提供烧录、开串口探测或真实 CAN 发送命令。

本次未烧录、未打开真实串口、未连接真实 CAN，也未进行无线实测。离线编译或单元测试只能证明相应的软件性质，不能证明接线、模块吞吐、急停效果或整机可运行。

正式调试前应由操作者完成：

1. 完成七轴校准与独立急停/防坠措施，确认 POSVEL 模式、CAN ID、量程及终端电阻。
2. 识别模块型号、逻辑电平与 PC 端稳定串口路径，验证上下行吞吐至少 5 KB/s 的预算与反馈年龄要求。
3. 验证上电保持 disabled，不存在自动使能/自动跟随。
4. 验证健康、新鲜的七轴 STATUS 和主臂 gravity 状态是 enable/follow 的前置条件。
5. 在可控条件验证主臂断流、从臂反馈断流、无线断流、CRC 错误、NACK、CAN 队列异常、退出进程与急停；任何一项不得自动恢复运动。
6. STOP 后先排除故障，再显式 reset、enable、follow；网络恢复本身不是重启运动的授权。
