# 真机验收与精度标定

## 必须明确的限制

本项目未在本轮做真机验证。软件测试和数学对拍不能证明电机型号、零位、限位、力矩方向或机械安全。软件ESTOP是冻结保持请求，不是独立硬件急停；主臂失能、通信断线或断电均可能下垂。必须有机械支撑、人员值守及可用的断电手段。

## 1. 参数来源，不猜测

用户已确认：全轴P_MAX=12.5664 rad；j1为DM4340、V_MAX=10 rad/s、T_MAX=28 N·m；其余轴为DM4310、V_MAX=30 rad/s、T_MAX=10 N·m。不能再将这些型号/量程描述为未获用户确认，但它们尚未设备读回，不代表实机验收完成。每轴仍须记录/核验ESC_ID/Master ID、输出编码器含义、外部传动比例、方向、软件offset、机械工作范围、力矩限制和电机TIMEOUT。历史全轴28Nm配置不适用于本配置；不要依照CAD的±6.28自动认定机械可转两圈。

统一关系：

```
a = direction × scale
q_joint = a × q_motor + offset
dq_joint = a × dq_motor
tau_joint = tau_motor / a
tau_motor_FF = a × tau_joint_FF
kp_motor = a² × kp_joint
kd_motor = a² × kd_joint
q_ref_motor = (q_ref_joint - offset) / a
```

主臂唯一方案为Pinocchio gravity FF + 电机内置MIT KP/KD，`status.mode='gravity'`。kp/kd在joint侧配置；position参考在激活时锁存实际q，velocity参考为0。kp=0自由拖动，kd为电机内环阻尼；kp>0拉回本次启用姿态，手拖后不会自动重锁参考。默认4秒对kp、kd、FF同时渐入；正/负角度侧重力倍率与gravity_phase保留。主臂旧模式切换、软件阻尼及软边界回推已移除，从臂协议/消息HOLD语义不变。

内置减速若已由电机固件处理，不要重复填写。需要实测输出轴与关节转角比例来确认外部scale。控制器和镜像只消费joint坐标。

如果旧标定使用 `sign × (motor_q + old_offset)`，新offset应为 `sign × old_offset`（scale=1时），不是直接复制所有字段。独立的旧tau_sign不是随意可迁移参数，必须确认力矩方向满足同一功率坐标关系。

## 2. 先离线验收

- 完成build、colcon test、mock_smoke。
- RViz模型的轴、长度、质量与实际机械一致。
- 七轴量程、地址、标定和机械限位已逐项审阅。
- 保留j4/j6屏蔽，直到实际过温原因处理、反馈温度和状态恢复并重新授权。
- 电机侧TIMEOUT实际读回验证，不能只根据手册“建议0.1–0.2s”认定已配置。
- 停止原项目控制程序与发送MIT探测的可视化程序。

## 3. 独立真机profile

复制 `src/dual_arm_bringup/config/hardware.uncommissioned.yaml` 为独立配置，填入明确设备路径，逐轴核验。个人配置 `config/leader.zero_20261215_235243.yaml` 已迁移为kp全0、kd承接旧阻尼值，零位未变；仍保持 `commissioned:false`。只有设备读回、限位/TIMEOUT等验收实际完成，才可填写commissioning字段；这些字段是操作者验收记录，不是自动硬件检测，不能为绕过启动检查设true。

串口节点仅支持现有cafe:4001 USB CDC；其他USB-TTL硬件需增加明确identity adapter并做协议验证，不能随意跳过设备身份检查。

## 4. 启动与操作

以下为未来真机操作说明，不是本轮已执行的命令。

1. 双臂有支撑，确认可随时断电，启动已核对profile：

```bash
source /opt/ros/jazzy/setup.bash
source ~/Desktop/llq/install/setup.bash
ros2 launch dual_arm_bringup teleop.launch.py profile:=/absolute/verified.yaml follower_port:=/dev/serial/by-id/verified-follower
```

2. 主臂硬件默认inactive，重力控制器也inactive。先确认描述、节点、从臂状态，不能因无主臂状态就直接启用从臂跟随。
3. 显式激活主臂（会探测并使能电机，必须另行授权与有人扶持）：

```bash
python3 ~/Desktop/llq/tools/leader_power.py on --supported-and-authorized
```

该工具先确认服务可用，然后激活主臂并立即切换已加载的控制器；激活控制器失败会尝试回退硬件inactive。这不是原子硬实时事务，必须机械支撑。硬件要求完整35个command接口claim（七轴各position/velocity/kp/kd/effort，另有49个state接口），有限等待未claim即失能锁停；停止控制器也锁停硬件，重新使用需退出排障后重启，不能靠自动重启恢复。反馈截止期始终独立生效，不会随claim宽限延长。

硬件探测要求全轴反馈。Pinocchio控制器要求七轴ERR_ENABLED且反馈新鲜；失败需定位问题，不要反复重试或扩大超时绕过。

`lower/upper` 是仍保留的外层硬阈值，只有固定一个MIT位置LSB的量化容差；不是经认证的物理安全限位。超出阈值会zero+FD，存在下垂危险，不是主动拉回保证。必须实测机械范围，不依赖已删除的软边界回推。

`effort_limit`对FF限幅，并按反馈估算 `FF + kp_active×(q_ref-q) - kd_active×dq`，总力矩超限触发故障。电机内部MIT PD不能由上位机软件逐时刻硬饱和；反馈采样间运动和通信延迟可能使实际力矩不同于估计。这些联锁不是安全认证功能，也不是总力矩始终受硬限幅的保证。须在支撑与物理急停条件下验收，故障失能可能下垂。

4. 先kp=0、小重力增益和低力矩阈值验证补偿方向、内环kd和FF限幅/估计总力矩故障；正负角度、多姿态分别检查。若需要kp>0，另行验收回拉启用姿态及其力矩边界。模型不准先标定测量，不能盲目增大gain到3倍以上。
5. 需要复位从臂历史锁停时请求 `/mirror_node/reset`；必须有新鲜真实反馈，复位不自动跟随。然后显式enable，核对状态，再follow。
6. 异常时调用 `/mirror_node/estop`，必要时直接物理断电。不要将 `enable:false` 当作冻结，它会失能坠落。
7. 正常结束先冻结从臂并扶住主臂，再停控制器和失能主臂：

```bash
ros2 service call /mirror_node/estop std_srvs/srv/Trigger '{}'
python3 ~/Desktop/llq/tools/leader_power.py off --supported-and-authorized
```

控制器停机与硬件失能之间不是持续托举保证；在整个过程始终支撑机械。停止launch后也不能假定从臂会永远保持，固件与供电条件必须独立验收。

## 5. 精度验收（量化，而非主观“跟得准”）

建议记录每轴 `q_leader`、映射目标、下发目标、`q_follower`、速度、反馈年龄、错误码与时间戳：

```bash
ros2 bag record /leader/joint_states /leader/status /follower/joint_states /teleop/state /tf
```

至少测试：零位重复性、正反向同点回位（回差）、多姿态静态误差、低速动态误差、长时间温漂、掉线与恢复。分别报告逐轴RMS、最大误差、稳态误差与延迟，不把限速造成的正常动态滞后误认为零位偏差。

编码器MIT位置为16位全量程：若P_MAX=12.5664，理论量化步距约0.0003835rad（0.022°）电机输出端；关节侧再乘scale。这个数字是协议量化，不是绝对精度，也不包含机械回差与标定误差。SET_TARGET使用float32不代表机械臂能达到float32对应的角度精度。

当前没有力反馈、碰撞规避、加速度/科氏补偿或认证安全功能。200Hz是非硬实时Linux目标频率，真实负载下需测抖动与截止期丢失。重力算法数学一致性不能替代质心/负载模型实测。
