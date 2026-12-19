# LLQ：解耦的七轴双臂遥操作（ROS 2 Jazzy）

## 三个独立分区（当前目录）

```text
llq/
├── leader_ws/       主臂 ROS 2：src、config、tools、build、install、log
├── follower_fw/     C 板固件：app、bsp、vendor、tests、Makefile
├── follower_ws/     从臂 ROS 2：URDF/重力计算验证骨架，等待模型
├── docs/            总体与操作说明
├── reports/         标定与测试证据
└── backups/         历史备份（不参与构建）
```

主臂和从臂工作空间分别构建、分别 source，不要同时加载二者来控制同一设备。
根目录 `src/config/tools/build/install/log` 暂为主臂工作空间的兼容链接，旧命令仍可使用；新操作优先进入对应工作空间。
原桌面的 `follower_gravity_ws` 保留为 `follower_ws` 的兼容链接。
旧构建产物已归档，不能作为本次新目录的构建结果。详细入口见 `docs/工作空间分区.md`。

独立新项目。参考原七轴系统和六轴 ROS 实现，但不修改它们。默认仅运行模拟硬件；真机标定和精度未在本轮验证。

## 当前启动策略

按用户要求，人工 `commissioned/commissioning` 标记不再阻止启动或激活；实际参数/设备与运行联锁保留，停用时发送失能。完整可复制命令见[启动策略调整](<docs/TIMEOUT门禁调整.md>)，该说明覆盖下文旧验收门禁描述。

## 操作手册

当前真机联调使用**逐飞无线串口**（SEEKFREE /dev/ttyACM0，`mirror.wireless.yaml`，目标/状态各 5Hz，j4 反向映射，全轴跟随）；`tools/llq hardware` 启动方式与完整序列见根目录 `命令.txt`。以下为各连接方式的历史与参考说明：

- [历史：从臂4Pin串口](<docs/从臂4Pin串口.md>)：早期 4Pin 方案（该文档记 USART6，固件 README 记当前板级为 USART1 PA9/PB7；两者均早于无线方案，接线以固件源码为准）。USB零位验证版已完整备份。
- [已废弃：从臂USB直连](<docs/从臂USB直连.md>)：原生USB零位版在C板验证成功；当前固件不再提供USB控制，对应 `mirror.usb.yaml` 已废弃。
- [早期逐飞无线设计记录](<docs/从臂C板无线POSVEL.md>)：保留历史设计及带宽限制；当前实际配置即上述无线方案。

- [主臂重力补偿首次故障诊断](<docs/主臂重力补偿故障诊断.md>)：整臂突然掉力时区分控制器首因与后续硬件锁停，不取消保护。
- [仅主臂启动](<docs/仅主臂启动.md>)：独立 `tools/llq leader` 入口，不需要从臂串口；含完整命令和先决条件。
- [从臂自动回零](<docs/从臂自动回零.md>)：`/mirror_node/home` 关节空间最小 jerk 回软件零点。

- [命令行与重力补偿调参](docs/命令行与重力补偿调参.md)：按顺序列出编译、模拟、状态观察、主臂kp/kd与从臂跟随、参数修改、真机启停命令及解释。
- [真机验收](docs/COMMISSIONING.md) · [验证记录](docs/VALIDATION.md)

## 模块与数据流

| 包 | 唯一职责 | 换硬件时的改动范围 |
|---|---|---|
| `dual_arm_description` | 七轴 CAD 模型、质量/质心、mesh | 更换模型资源并验证关节名称 |
| `dual_arm_interfaces` | 明确的反馈有效性消息 | 通常不变 |
| `dual_arm_hardware` | 传输 adapters、MIT 编解码、标定、生命周期 | 修改对应 adapter/硬件参数 |
| `dual_arm_controllers` | Pinocchio 重力前馈、电机内置 MIT KP/KD 指令、反馈力矩联锁 | 模型与逐轴控制参数 |
| `dual_arm_teleop` | 映射、实际对齐、从臂协议、联锁 | 映射或从臂 adapter |
| `dual_arm_bringup` | 校验配置、组合模块、launch/RViz | 设备和场景配置 |

```text
controller_manager 200Hz → C++ GravityController → q/dq/kp/kd/FF → LeaderSystem → MIT → 主臂
                              ↑                           ↓
                         Pinocchio           新鲜反馈/校准/错误码
                              ↓ 同采样时间戳的JointState + LeaderStatus
                           MirrorCore（无线5Hz，有线最高50Hz）→ CRC16 → 从臂固件
                              ↑                  ↓
                       真实误差/联锁 ← STATUS/ACK/NACK

JointState → robot_state_publisher → TF → RViz（不直接访问CAN）
```

控制与通信在明确的 interface 处解耦。纯算法模块不导入 ROS，也不打开设备；mock/serial 和 mock/达妙/SocketCAN 是同一 seam 的不同 adapters。

## 主臂唯一控制方式

主臂只使用 **Pinocchio gravity FF + 电机内置MIT KP/KD**，状态 `status.mode='gravity'`；没有主臂模式切换服务。激活时锁存实际关节位置q作为position参考，velocity参考为0。kp=0用于自由拖动，kd由电机内环提供阻尼；kp>0会把主臂拉回本次启用时的姿态，不是随手拖动后重新锁存。

kp/kd配置在joint侧。令a=direction×scale，电机侧kp/kd均乘a²，前馈力矩乘a；35个command接口（七轴各position/velocity/kp/kd/effort）及49个state接口、完整claim联锁均保留。默认4秒同时渐入kp、kd与FF。effort_limit限制FF，并依据反馈估算PD+FF总力矩，超限触发故障；**不能对电机内部PD在软件中逐时刻硬饱和**。这不是认证安全功能，物理急停、机械支撑和独立验收不可省略。从臂协议/消息中的HOLD保持语义不变。

## 快速开始：不接硬件

```bash
cd ~/Desktop/llq
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
ros2 launch dual_arm_bringup mock.launch.py rviz:=true
```

mock 自动激活模拟主臂，但**不会自动使能从臂或开始跟随**。mock 是简单数值 plant，不模拟真实重力、摩擦、间隙和刚度；因此 mock 配置重力增益为0，不以模拟结果宣称实机精度。

也可使用快捷入口：`tools/llq build`、`tools/llq test`、`tools/llq mock rviz:=true`、`tools/llq display`、`tools/llq smoke`，不依赖终端当前目录；默认不访问真机。

另一个终端（source相同环境）：

```bash
ros2 service call /mirror_node/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /mirror_node/follow std_srvs/srv/SetBool '{data: true}'
ros2 service call /mirror_node/estop std_srvs/srv/Trigger '{}'
ros2 service call /mirror_node/reset std_srvs/srv/Trigger '{}'
```

reset 只在匹配应答及新的健康反馈后解除锁存，**不会自动跟随**。`follow:false` 与 estop 一样冻结并锁停；`enable:false` 才是电机失能，存在下垂危险。

纯模型显示：`ros2 launch dual_arm_bringup display.launch.py`。显示模式的滑条仅产生 JointState，没有有效性消息，不能被镜像节点当作健康主臂驱动从臂。

## 无硬件验收

```bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
python3 tools/mock_smoke.py
```

最后一条只允许固定mock launch，使用DDS域87，检查七轴健康、TF、主臂gravity模式、模拟从臂使能/跟随、冻结、复位不自动重启和状态发布频率，并退出其启动的进程。结果在 `reports/`；历史通过记录不代表本版已经测试，见验收记录。

当前模型独立重力对拍及复现说明见 `src/dual_arm_controllers/README.md`。

## 真机：默认拒绝未验收配置

`hardware.uncommissioned.yaml` 是**未验收模板**，不是可直接使能的实机配置。用户已确认全轴 P_MAX=12.5664 rad；j1为DM4340，V_MAX=10 rad/s、T_MAX=28 N·m；其余轴为DM4310，V_MAX=30 rad/s、T_MAX=10 N·m。这是用户确认值，尚未设备读回，不等于完成验收。

复制该模板到自己的配置，核对设备读回、零位、方向、传动比、机械限位和TIMEOUT，再填写commissioning检查及明确设备路径。目前仍为 `commissioned:false`，不能仅为绕过检查将字段设true。个人配置 `config/leader.zero_20261215_235243.yaml` 已迁移为kp全0、kd承接旧阻尼值，零位保持不变；迁移不代表真机验收。

```bash
ros2 launch dual_arm_bringup teleop.launch.py \
  profile:=/absolute/path/to/verified.yaml follower_port:=/dev/serial/by-id/your-follower
```

真机仅启动 inactive 主臂和关闭的跟随门，**还需显式激活硬件与控制器**。具体顺序和风险见 `docs/COMMISSIONING.md`。本轮没有连接、使能、设零或烧录任何真机。

## 精度说明

- 统一关节坐标：`q_joint = direction × scale × q_motor + offset`。速度、力矩按功率一致关系换算。
- 位置/速度/力矩单位固定 rad、rad/s、N·m，不用UI显示小数位冒充物理精度。
- 控制侧按关节名映射模型，不假设Pinocchio内部向量顺序。
- 主从使用真实从臂反馈判断对齐，发布逐轴跟踪误差和最大误差。
- 帧浮点精度不等于机械精度：编码器量化、零位误差、外部传动、摩擦、负载、通信延迟均需实机测量。
- j4/j6 屏蔽仅存在于 mock 默认配置（hold_joints=[4,6]）；当前 `mirror.wireless.yaml` 为全轴跟随（hold_joints 空）且 j4 反向映射（sign=-1）。换 mirror profile 时必须核对 sign/hold_joints 语义。
- 200Hz是软件目标频率，不是硬实时保证；当前系统是否授予RT权限必须另行配置验证。

## 来源与保护

CAD来源及SHA256在描述包 `SOURCE_MANIFEST.json`；历史配置只读快照在 `docs/reference_legacy_config.yaml`，不会被launch加载。`follower_fw` 是本仓库内独立维护的从臂固件（相对初始导入已改动：j3 重分配到 CAN2、软件零位按 2026-12-17 报告重标、测试增益 kp=40/kd=1.5），协议仍为兼容 CRC16 查询应答版，需单独验收；USB零位验证版完整归档在 `backups/`。

不要同时运行原项目的硬件控制/可视化采集脚本。新主控设备锁能约束合作进程，不能阻止不遵守锁的旧程序，串口exclusive也不能替代操作规范。
