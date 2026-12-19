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

命令行补偿/回零使用 `control.launch.py` + `follower.gravity.yaml`（operation_mode=cli，正常KP=0）。
Viser使用 `viser_control.launch.py` + `follower.viser.yaml`（operation_mode=viser，六轴20/1.5、夹爪1/0.1持续保持）。
两种模式不能同时占CAN；切换前支撑、off并退出旧节点。启动均不自动使能。
CLI节点拒绝Jog，Viser节点拒绝home；网页也要求状态operation_mode=viser才允许发送。

## 数据和安全门禁

- 模型**直接从** `follower_description/urdf/follower.urdf` 与原始 STL 加载。J0–J5 单位 rad；夹爪只选 J6L（米，`0` 闭合、`-0.058` 全开），J6R 由 URDF mimic `-J6L` 预览；不替换为简化夹爪。
- 实测订阅 `/follower/joint_states` (`sensor_msgs/JointState`)，要求 J0–J5、J6L/J6R 完整、有限、夹爪镜像一致，0.5 秒内新鲜；缺失或过期即禁止发送。
- 状态订阅 `/follower_gravity/control_status` (`std_msgs/String` JSON)，只在 `active` **严格为** `true`、`feedback_valid` **严格为** `true`、`fault` **严格为空字符串**且 `operation_mode=viser`时放行，且状态 0.5 秒内新鲜。
- 单次累计目标差额外限制：臂 ≤0.50 rad、J6L ≤0.010 m；服务端限制单条轨迹不超过15秒并独立核对速度、反馈和限位。空夹爪/未知负载有坠落风险。
- 点击“①预览”显示绿色原始模型目标及实测差，**不会发命令**；点击“②请求发送”、勾选“③我确认风险”、再点击“④确认发送”时，才会调用 `/follower_gravity/jog` (`follower_interfaces/srv/Jog`)，请求 `joint_name, target`。任意目标更改或状态掉线使确认失效；服务返回 `accepted, reason`，页面展示状态及实时差，不把服务接受误称为运动完成。
- 布局参考原项目 Viser 的“逐轴点动”：每个关节单独一组实测值与 `−/+`。连续点击在同一轴未发送预览目标上累加，绿色模型实时更新，不发控制指令。旋转轴每次点击0.005–0.50 rad（默认0.10），夹爪0.0005–0.010 m（默认0.005）。预览可累计到URDF范围端点，但远目标仍会被执行门禁拒绝；不是无限制真机移动。最终仅提交一条符合执行限制的绝对目标轨迹，不自动排队许多小步。
