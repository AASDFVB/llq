# 从臂重力补偿工作空间（ROS 2 Jazzy）

**状态：已有真实 URDF、只读反馈显示和重力估算。只计算不出力，尚未验证实物动力学或接入 C 板。**

本工作空间独立于 LLQ，不修改主臂、从臂固件、电机参数或标定。

## 包结构
- `follower_description`：原始夹爪 URDF、mesh 与临时 J6 旋转显示模型。
- `follower_gravity`：Pinocchio 关节侧/电机侧重力估算及测试。
- `follower_bringup`：模型显示、PCAN 只读反馈和重力观察 launch。

## 构建
请在一个只加载 ROS Jazzy、未加载旧 LLQ 工作空间的新终端中执行：

```bash
cd /home/ubuntu-24-04/Desktop/llq/follower_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon list
```

运行方法与参数位置见 `src/follower_gravity/README.md`。没有电机使能或力矩下发入口。

## 提供模型
将完整从臂模型路径发给助手，或把 URDF 及资源分别放入
`src/follower_description/urdf/`、`src/follower_description/meshes/`。
模型资料见 `docs/模型交付清单.md`。

后续目标：电脑 Pinocchio 验证 → 主机端 C 对拍 → C 板本地高频计算。
计算节点仅消费 JointState，不打开 CAN；可选只读反馈节点仅查询位置寄存器，不使能、不发 MIT 或寄存器写入。
