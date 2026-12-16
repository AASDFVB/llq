# 验收记录

## 本版范围与结果

独立目录 `/home/ubuntu-24-04/Desktop/llq`，ROS 2 Jazzy。本版主臂统一为 **Pinocchio gravity FF + 电机内置MIT KP/KD**。没有连接真机、使能电机、设零、清错、烧录或发送硬件控制命令。以下最新结果由本轮父会执行并回报；本次文档编辑未额外启动测试或真机。

- 统一构建6个包成功：描述、接口、硬件、控制器、镜像、bringup。
- 本版colcon test：127项，0错误、0失败；其中实际用例121项（硬件29、控制器11、镜像67、配置14），另含6个包装项。
- 真实DDS mock集成通过，主臂`status.mode='gravity'`，并断言旧主臂位置保持服务不存在；从臂freeze/reset流程正常。从臂协议/消息HOLD语义保留，不等同于已移除的主臂服务。
- mock状态频率约200.87Hz；仅代表本次机器负载下观测，不是硬实时保证。
- 个人配置offset与已确认量程离线断言不变；不等于设备读回或真机验收。

## 本版控制契约（实现与验收边界）

- 七轴各position/velocity/kp/kd/effort，共35个command接口；49个state接口；完整claim联锁保留，不能退回仅claim七个effort接口。失去claim锁停，首次等待claim有有限窗口，反馈截止期独立生效。
- kp/kd为joint侧，`a=direction×scale`，电机侧kp/kd均乘a²，FF力矩乘a。激活时锁存实际q为position参考，velocity参考为0。
- kp=0用于自由拖动，kd由电机内部提供阻尼；kp>0回拉本次启用姿态，不随手拖重新锁存。默认4秒同时渐入kp、kd与FF。
- 重力正角度侧倍率、负角度侧倍率及phase保留；旧主臂模式切换、软件阻尼、独立保持增益及软边界回推配置移除，外层lower/upper故障阈值保留。
- effort_limit限制FF，并按反馈估算PD+FF总力矩，超限故障。**电机内环PD不能被软件逐时刻硬饱和**；实际力矩可能不同于延迟反馈估计，不能声称总力矩始终被硬限幅或获得安全认证。物理急停、机械支撑及人员值守不可省略。
- 真实启停CLI保持原有`leader_power.py on/off --supported-and-authorized`语义；从臂enable/follow/estop/reset及HOLD协议保留。

## 上轮历史记录（不代表此版测试）

以下是更换控制方案前的离线记录，仅供追溯，不能作为本版通过证明：

- 当时6包构建通过，colcon统计89项（84实际用例+5包装项），0错误/失败/跳过。
- 当时DDS mock验证七轴健康、TF、从臂使能/跟随、旧主臂位置保持、冻结、复位等流程；旧主臂服务已在本版删除，不能再照该记录操作。
- 当时独立C++ Pinocchio模型对参考算法129姿态：最大绝对差1.7763568394002505e-15 N·m、RMS 3.0766922206251098e-16 N·m。该历史数学对拍不等于本版测试，更不等于实机托举精度。
- 当时纯mock动态测试及约200Hz短窗观测不是真机或全栈动态精度认证。
- 历史审阅修正包括ERR1语义、设备身份锁、IO仅新command发送、未激活退出不发MIT、FC后清旧反馈、claim锁存和失败回退、mirror边界从主臂profile派生。当前行为应以本版测试及文档为准，不能沿用旧软边界弹簧描述。

## 用户确认与仍待实机验收

- 用户已确认全轴P_MAX=12.5664 rad；j1为DM4340、V_MAX=10 rad/s、T_MAX=28 N·m；其他轴为DM4310、V_MAX=30 rad/s、T_MAX=10 N·m。不能描述为量程未获用户确认；但尚未设备读回，不代表已commission。
- 个人配置[leader.zero_20261215_235243.yaml](../config/leader.zero_20261215_235243.yaml)已迁移为kp全0、kd承接旧阻尼值；零位未变，`commissioned:false`保持。
- 设备读回、方向/零位/传动比实测、真实机械限位、TIMEOUT、散热、重力参数、负载及估计总力矩故障边界仍待真机验收。已有零位文件不等于零位重复性已验收。
- j4/j6历史发热屏蔽保留。
- STATUS协议没有源时间戳/计数器，200ms是本机接收年龄，不保证排除设备/USB缓存旧帧；CRC不是重放保护。
- 用户态Linux非硬实时；历史记录有FIFO权限及Jazzy旧接口弃用警告，不能据此宣称本版实时权限已解决。
- 原始CAD base_link惯性曾使KDL发root惯性警告；若改变模型消除此类警告，需重新对拍，不可静默改模型。
- 软件freeze不替代硬件急停，zero+FD可能下垂。失去控制器后的硬件故障锁存，排障后重启，不自动重连。
- 没有碰撞安全、认证功能安全、实机绝对精度或负载下稳定性认证。

## 离线复现

```bash
cd ~/Desktop/llq
tools/llq build
tools/llq test
tools/llq smoke
```

报告入口：[单元测试日志](../reports/unit_tests.log)、[mock验收](../reports/mock_acceptance.json)、[mock启动日志](../reports/mock_launch.log)。这些文件以各自实际生成批次为准，不可仅凭存在就认定属于本版。
