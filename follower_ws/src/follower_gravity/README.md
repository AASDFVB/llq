# 从臂重力估算（不出力）

原只读观察入口保持不变。另新增实验性六轴直接控制入口，尚未真机出力验收：见工作空间 `docs/PCAN直接重力控制.md`；控制配置为 `config/follower.gravity.yaml`，含kp/kd。不要把两种模式混用。

计算与主臂相同：Pinocchio 使用实测关节姿态和 URDF 质量/质心求广义重力力矩。
只输出 J0–J5 六轴；夹爪 J6L/R 固定在设定开度，计入重量。第7电机与夹爪位移的关系未标定，不输出其补偿力矩。
临时 `follower_visual_j6.urdf` 仅供显示，禁止用于动力学。

## 参数修改位置

- `src/follower_gravity/config/gravity.yaml`：格式参考主臂的普通 profile。顶部为重力向量/反馈超时/固定夹爪位置；`joints:` 中逐轴配置 `direction`、`ratio`、`offset`、`effort_limit`；`controller.gravity_gains` 为六轴增益。无 kp/kd 控制输出，不伪造尚未实现的参数。
- 组合入口的采集和计算共同加载上述 profile，避免维护两套映射。`src/follower_bringup/config/feedback_zero.yaml` 仅保留给独立 `feedback.launch.py` 显示入口；若单独启动该入口，映射必须与本 profile 一致。输入位置已经转换为关节角，计算时不再除一次传动比。
- `src/follower_description/urdf/follower.urdf`：连杆质量、质心、惯量与关节轴；不能用改增益掩盖错误模型。

力矩换算：`tau_motor = direction * tau_joint / ratio`。J0/J2 的 ratio=2；其他为1。
方向来自当前显示映射，不是从臂C板当前标定。请逐轴核对后才能移植，禁止直接照抄到固件。
不考虑传动效率/摩擦；计算限幅不是物理保护或已验收的设备上限。
修改配置后重启观察节点即可，不重标零、不写设备。

## 启动

每个终端：
```bash
cd ~/Desktop/llq/follower_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=92
```

如果 PCAN 只读反馈/RViz 已在运行，只增加计算：
```bash
ros2 launch follower_bringup gravity.launch.py
```

若尚未启动，且 can0 已 UP/1Mbps、无其他控制器占用：
```bash
ros2 launch follower_bringup gravity.launch.py with_feedback:=true
```
指定自己修改的配置：`ros2 launch follower_bringup gravity.launch.py profile:="$PWD/src/follower_gravity/config/gravity.yaml" with_feedback:=true`。
两种方式二选一，不能重复启动 CAN 采集器。纯虚拟滑块同名话题不是实物反馈，观察节点不能自动识别来源；真机估算时不要同时运行 display.launch.py。

查看结果：
```bash
ros2 topic echo /follower_gravity/joint_torque --once
ros2 topic echo /follower_gravity/motor_torque --once
ros2 topic echo /follower_gravity/status --once
```
`effort` 字段是估算，不是电机实测力矩。`valid` 仅表示这次输入/计算有效，不表示模型已经过实机验收。
源反馈过期、缺轴、重复名、NaN、未来/倒退时间戳时不发布新力矩，状态标为 invalid。
只按完整采样批次发布时间，非严格同步七轴采样，不能用于动态控制。
Ctrl+C 只停止估算或只读显示，没有使能/失能动作。实际设备若由别的程序使能，关闭本窗口不会替它失能。
