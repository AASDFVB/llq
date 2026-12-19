# 主臂 ROS 2 工作空间

本目录负责主臂模型、硬件适配、重力补偿、回零与现有主从镜像入口。
`dual_arm_teleop` 暂留此处，因为现有联调由它消费主臂反馈；新的从臂模型验证在兄弟目录 `follower_ws`，不是重复的电机控制入口。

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
