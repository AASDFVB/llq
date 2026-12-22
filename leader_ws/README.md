# 主臂 ROS 2 工作空间

本目录负责主臂模型、硬件适配、重力补偿与回零。
主臂已按用户实物配置改为**六轴（J0–J5）**：URDF、控制器、硬件插件和主臂 profile 均不再包含 J6。旧 `dual_arm_teleop` 镜像包（`mirror_node`、七轴滑块）、`teleop.launch.py`、`tools/llq hardware` 和 `mirror*.yaml` 已删除；只读六轴滑块迁到 `dual_arm_bringup`（`slider_gui`），从臂跟随使用 `follower_fw/tools/gravity_follow.py`，串口协议/链路工具迁到 `tools/llq_wire`。

```bash
cd /home/ubuntu-24-04/Desktop/llq/leader_ws
tools/llq build
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

参数在 `config/`。启动入口 `tools/llq` 用法不变。仅查看参数（不访问设备）：

```bash
tools/llq leader --show-args
```

`reports`、`follower_fw` 是指向项目公共证据和固件的兼容链接，不是第二份副本。
不要在迁移后重用原位置的 CMake 缓存；旧产物保存在根目录 `backups/layout_before_*`。
