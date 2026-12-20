# 从臂 Viser 本机预览

`viser.launch.py` 仅起网页预览节点；不启动硬件、不使能、不访问 CAN。WebSocket 与网页仅绑定 `127.0.0.1:8080`。不提供外网绑定参数。

## 环境及离线启动

已有 `/home/ubuntu-24-04/Desktop/gongchenDM7/.venv_viser` 含 Viser 1.1.1、trimesh 和 pinocchio，并已确认在 source ROS Jazzy 后可导入 `rclpy`。建议构建完毕后在**同一 shell**执行：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/ubuntu-24-04/Desktop/llq/follower_ws
colcon build --packages-up-to follower_bringup --symlink-install
source install/setup.bash
export PATH=/home/ubuntu-24-04/Desktop/gongchenDM7/.venv_viser/bin:$PATH
ros2 launch follower_bringup viser.launch.py
```

若 `ros2 launch` 的 Node 执行器仍使用系统 Python（因为 `#!/usr/bin/env python3` 的 PATH 行为随 ROS 安装方式而异），改用明确解释器执行安装后的脚本：

```bash
source /opt/ros/jazzy/setup.bash
source /home/ubuntu-24-04/Desktop/llq/follower_ws/install/setup.bash
/home/ubuntu-24-04/Desktop/gongchenDM7/.venv_viser/bin/python /home/ubuntu-24-04/Desktop/llq/follower_ws/src/follower_bringup/scripts/viser_jog.py
```

在本机浏览器打开 http://127.0.0.1:8080 。只启动此 UI 而不启动驱动时，预览及发送应保持禁用，不能据此验证真机。

## 独立控制模式

命令行补偿/回零使用 `control.launch.py` + `follower.gravity.yaml`（operation_mode=cli，正常增益取自身 `controller`）。
Viser使用 `viser_control.launch.py` + `follower.viser.yaml`（operation_mode=viser，持续位置保持）。开启 `reuse_cli_parameters` 时复用同目录 CLI 的空载重力增益与 `payload`，六轴持续使用 CLI `home.kp/kd`，夹爪使用 CLI 标定与逐轴夹爪参数。Viser 点动限速、单次距离和时长保持独立。页面显示的是解析后的文件值，不是运行中参数回读；修改后需安全重启控制器和网页。
网页默认空载。停稳后确认实物夹牢再开启补偿，等 `payload_scale=1` 再运动；卸载先可靠支撑重物、确认机械臂不再承重，再关闭补偿，等比例归零再操作夹爪。开关不检测夹持力，也不直接命令夹爪。
两种模式不能同时占CAN；切换前支撑、off并退出旧节点。启动均不自动使能。
CLI节点拒绝Jog；Viser现支持 `/follower_gravity/home` 仅六轴回零，夹爪保持原目标不闭合。
Viser回零使用有效六轴持位增益、home速度和保护参数，到位后持续保持零位；CLI回零后恢复普通增益。
网页要求状态operation_mode=viser才允许发送。home与jog/path互斥，取消仍用cancel_home，不是急停。

## 数据和安全门禁

- 模型**直接从** `follower_description/urdf/follower.urdf` 与原始 STL 加载。J0–J5 单位 rad；夹爪只选 J6L（米，`0` 闭合、`-0.058` 全开），J6R 由 URDF mimic `-J6L` 预览；不替换为简化夹爪。
- 实测订阅 `/follower/joint_states` (`sensor_msgs/JointState`)，要求 J0–J5、J6L/J6R 完整、有限、夹爪镜像一致，0.5 秒内新鲜；缺失或过期即禁止发送。
- 状态订阅 `/follower_gravity/control_status` (`std_msgs/String` JSON)，只在 `active` **严格为** `true`、`feedback_valid` **严格为** `true`、`fault` **严格为空字符串**且 `operation_mode=viser`时放行，且状态 0.5 秒内新鲜。
- 单次累计目标差额外限制：臂 ≤0.50 rad、J6L ≤0.010 m；服务端限制单条轨迹不超过15秒并独立核对速度、反馈和限位。空夹爪/未知负载有坠落风险。
- 点击“①预览”显示绿色原始模型目标及实测差，**不会发命令**；点击“②请求发送”、勾选“③我确认风险”、再点击“④确认发送”时，才会调用 `/follower_gravity/jog` (`follower_interfaces/srv/Jog`)，请求 `joint_name, target`。任意目标更改或状态掉线使确认失效；服务返回 `accepted, reason`，页面展示状态及实时差，不把服务接受误称为运动完成。
- 布局参考原项目 Viser 的“逐轴点动”：每个关节单独一组实测值与 `−/+`。连续点击在同一轴未发送预览目标上累加，绿色模型实时更新，不发控制指令。旋转轴每次点击0.005–0.50 rad（默认0.10），夹爪0.0005–0.010 m（默认0.005）。预览可累计到URDF范围端点，但远目标仍会被执行门禁拒绝；不是无限制真机移动。最终仅提交一条符合执行限制的绝对目标轨迹，不自动排队许多小步。

## 末端 XYZ 直线路径

- “末端 XYZ 直线路径”是独立流程，保留全部逐轴交互。目标 XYZ 单位米，采用原始 URDF 基座坐标；末端 frame **`j5_Link` 是 J5 末端夹爪基座，不是指尖，也不是标定 TCP**。起点来自完整实测，规划固定起始朝向及 J6L 开度，不从单轴绿色目标起步。
- 规划器 `follower_gravity.cartesian.CartesianPlanner` 的轴配置来自已安装 `follower_gravity/config/follower.viser.yaml` 中六个 `joints` 映射，使用共享 `load_planning_axes` 叠加 `planning_limits.yaml` 的规划限位，**不改变关节映射或配置参数值**；模型加载和整条规划位于独立后台线程，不在硬件控制循环或 UI 刷新循环内。实测模型姿态不被规划限位裁剪。
- 可先“填入当前末端 XYZ”，后台用实测关节计算 `j5_Link` 坐标，再修改目标；填入本身不规划、不运动。点击“①规划完整路径”只计算：生成独立 UUID `plan_id`，显示橙色原始模型**整条关节路径动画**及末端 XYZ 折线。不是只预览或发送终点。动画完成后才能“②请求发送”，再勾选“③风险”和“④二次确认”才调用 `/follower_gravity/execute_path` (`follower_interfaces/srv/ExecutePath`)。请求为完整 `positions`（逐点 J0…J5，Nx6 展平）、`times`（N 个累计秒，首点 0）、`gripper_position`（规划时 J6L 米）及 `plan_id`。
- 预览与执行共用 `follower_gravity.motion_contract.path_times/path_sample`，每段采用两端停点的五次 min-jerk：峰值速度 `1.875*delta/T <= 0.08 rad/s`、峰值加速度 `5.774*delta/T² <= 0.2 rad/s²`，每段至少 0.25 秒。完整路径只接受 2–100 点、总时长不超过 60 秒；超过限制即整条失败，**不静默删点、不同步跳到终点**。
- 修改 XYZ、状态/反馈超过 0.5 秒或不再 active viser、任一关节相对起点漂移超过 0.02 rad、夹爪漂移超过 0.001 m 均清除规划和确认。发送时重新独立复核，并消费本次预览；重发必须重新规划。路径与逐轴的待响应请求在本页互斥，运动互斥与完整限制仍由服务端再次复核。
- “取消正在执行的路径”仅在新鲜 active viser 状态和完整实测下调用 `/follower_gravity/cancel_path` (`std_srvs/srv/Trigger`)，不会使能；离线不会代替硬件安全停机。取消按钮会立即撤销本地预览与确认。页面只显示匹配本次 `plan_id` 的新鲜 `path_state/path_reason/path_duration`，不会把历史完成状态或 `accepted` 当作本次完成。
- **仅运动学预览，不是动力学仿真，没有避障，也没有完整动力学认证。** 显示同一控制配置不代表动画模拟了 KP/KD、重力补偿、负载或实际跟踪误差。真机执行逐段关节插值而非连续笛卡尔伺服，路点之间有笛卡尔离散误差。模型动画、末端折线和服务接受均不是碰撞安全或实际完成证明。先清空工作区、支撑潜在负载，再由操作者决定是否确认。
- 生成新服务接口后需按上述命令重新构建并由操作者安排重启 UI；仅修改源码不会更新正在运行的进程。实现和离线检查不会调用真实服务、不会重启进程、不会打开 CAN 或自动使能。

## 只读 XYZ 规划与动画

脚本参数 `--readonly` 使用 `/follower_display/joint_states` 的完整反馈，仍检查所有 J0–J5、J6L/J6R 有限、夹爪镜像一致和 0.5 秒新鲜度。只读预览不要求控制器 active，也不依赖控制状态的新鲜度；可以填入当前 XYZ、修改目标、后台规划、重播完整橙色动画。修改目标、反馈过期或起点漂移仍会撤销预览。若起点超出规划限位，保留真实姿态显示，但规划仍须通过规划器限位检查，不会裁剪起点。

只读节点**不创建 Jog、ExecutePath 或 cancel_path 服务客户端**，发送按钮始终禁用，回调即便被直接触发也拒绝发送。只读“取消本地预览”只丢弃动画、规划和确认，不尝试访问取消服务。控制模式的逐轴/路径服务互斥、新鲜 active viser 门禁和二次确认流程保持不变。
