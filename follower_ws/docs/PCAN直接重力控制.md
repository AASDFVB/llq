# 从臂 PCAN 直接重力控制（实验版，未真机出力验收）

与主臂相同的操作顺序：启动默认 inactive → 明确 on → 检查反馈 → 明确 off。
实现为100Hz目标的 Python ROS 控制循环，不是主臂200Hz C++ ros2_control插件，非硬实时。
不经过 C 板、不改变固件；仅控制电机1–6，电机7完全不接管，现场必须确保它未使能。
原始夹爪URDF固定开度求重力，临时旋转J6禁止用于动力学。

## 参数文件

`src/follower_gravity/config/follower.gravity.yaml` 是控制配置（不要与只读估算 gravity.yaml 混用）。
`joints`：方向、ratio、offset、p/v/t量程、lower/upper、关节侧effort_limit。
`controller`：六轴gravity_gains、kp、kd、ramp_seconds，均按J0..J5排列。
kp/kd是关节侧：电机侧=关节侧/ratio²；前馈电机力矩=direction*关节力矩/ratio。
XOUT显示零点不等于MIT反馈P_M零点，on前会读取两寄存器差值并桥接，任意读回失败拒绝使能。

**默认 gravity_gains 全0、kp全0、kd=0.1：on不会托举，仅低阻尼使能。必须可靠支撑，
逐轴确认重力方向、模型和限矩后才能逐步调整增益；不要直接抄主臂数值。**
配置限位±3是沿用已有从臂范围的待核实初值，不是已验收机械范围。
MIT的设备电机侧总力矩不能由PC按周期硬饱和；估算PD+FF超限、反馈错误、过期等会锁停并尝试失能，可能下垂。
电脑挂死或断线时失能帧无法保证送达，电机侧通信超时保护、物理急停和机械支撑不可省。

## 启动（本轮仅离线测试，未执行下面真机命令）

先关闭现有只读PCAN采集/主臂控制，禁止并发占用。不要给C板与PCAN两套发送者同时控制。
新终端：

```bash
cd ~/Desktop/llq/follower_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=92
ros2 launch follower_bringup control.launch.py \
  profile:="$PWD/src/follower_gravity/config/follower.gravity.yaml"
```

另开终端加载同一环境/域。确认机械支撑、独立急停、电机通信超时可用，电机7已失能后：

```bash
ros2 run follower_gravity follower_power on --supported-and-authorized
ros2 topic echo /follower_gravity/control_status --once --full-length
ros2 topic echo /follower/joint_states --once
```

启动只打开CAN，不使能、不发目标；只有on才开始探测/设备量程校验、使能和渐入力矩。
off前支撑机械臂：

```bash
ros2 run follower_gravity follower_power off --supported-and-authorized
```

确认失能后在启动终端Ctrl+C。off失败或反馈不确认时保持支撑并用物理断电；
故障锁存不允许反复on清除，先诊断并重启节点。节点无跟随或夹爪动作。
此ROS后台循环不能保证进程冻结时失能，软件不是安全PLC。

## 六轴回零（仅离线测试通过，未真机试跑）

正常gravity使能且渐入完成、六轴反馈健康、速度小于0.05 rad/s时，可显式请求：

```bash
ros2 service call /follower_gravity/home std_srvs/srv/Trigger '{}'
ros2 service call /follower_gravity/cancel_home std_srvs/srv/Trigger '{}'
```

目标是从臂原软件零位，只有J0–J5。关节空间五次轨迹不避障。
`home`配置段有六轴kp/kd、max_velocity（峰值速度上限）、到位容差和收敛超时。
正常结束或取消恢复原增益；状态home_state=succeeded才表示实际到位，not_reached不是成功。
收敛超时只返回重力模式并报告未到位，跟踪误差/反馈/力矩故障仍会锁停。
不要复制主臂已删除保护的回零实现。首次执行前核对J0圈数和全路径安全。
