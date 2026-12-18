# ROS 2 WBC 仿真接口

当前实现包括 ROS 2 Humble 节点、传输接口和 Isaac Sim 适配器，包含手柄、夹爪控制和技能 Action。默认使用相对名称，可通过 ROS 命名空间/重映射隔离实例。消息定义位于 `src/wbc/legged_wbc_interfaces`。

| 名称 | 类型 | 方向（相对于 WBC 节点） | 说明 |
| --- | --- | --- | --- |
| `wbc/robot_state` | `legged_wbc_interfaces/msg/RobotState` | 订阅 | 每个采样完整提供 18 个关节和 IMU；名称及顺序必须严格与 `joint_order.hpp` 一致。 |
| `wbc/task_target` | `legged_wbc_interfaces/msg/TaskTarget` | 订阅 | 机体速度和绝对末端目标；只在 WBC 模式接收。 |
| `wbc/joint_command` | `legged_wbc_interfaces/msg/JointCommand` | 发布 | 关节位置、速度、PD 增益和前馈力矩。仅在核心命令有效时发布。 |
| `wbc/status` | `legged_wbc_interfaces/msg/WbcStatus` | 发布 | 当前模式、反馈是否超时、命令有效性和最近一个模式请求的结果。 |
| `wbc/set_mode` | `legged_wbc_interfaces/srv/SetMode` | 服务 | 提交 WBC、Hold、Lie 或 Stand 请求。 |

速度为机体坐标系 `vx, vy, wz`，单位 m/s、m/s、rad/s。末端目标沿用现有策略约定：x/y 相对 link0、z 为世界高度，四元数按 wxyz；接入 Isaac 时仍需核对该混合坐标约定。节点参数 `ground_height` 为策略计算前将输入世界 z 转为训练参考高度，状态报告时再转回世界高度。进入 WBC 时训练参考下末端设为 `(0.450, 0, 0.578, 1, 0, 0, 0)`，上游应在看到 WBC 状态后再发布当前世界坐标中的任务目标。

模式服务返回的 `queued` 只表示请求已排队，并不保证状态切换成功；使用响应的 `request_id` 对照状态中的 `last_request_id` 与 `last_request_accepted`。同时只允许一个排队请求。服务请求失败例如反馈超时、已有请求或控制器故障时，`reason` 给出原因。持续跟踪模式是否到达目标还需观察 `mode`。默认 Hold 达到稳定条件后才能进入 WBC；Hold 和 Lie 是独立的请求，手柄的连按逻辑属于后续输入适配器。

节点默认使用单线程执行器、系统稳态时钟和策略 `dt` 运行；状态接收超时默认 0.1 秒，任务目标超时默认 0.25 秒，分别可用 `feedback_timeout`、`task_timeout` 参数修改。任务超时会将目标速度置零并保持最后末端目标；状态超时或无效反馈使核心锁定 Fault 并停止发布关节命令，当前需要重启节点。命令接收方必须自行监测命令超时并停止使用旧命令。超时仅依据本节点的接收时间，不能检测发布者反复发送过期样本。仿真暂停、倍速运行和 `/clock` 的时间语义仍需在 Isaac 接入阶段确定。

构建与启动（使用系统 ROS 环境，避免混入 Conda Python 库）：

```bash
./scripts/build.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run legged_wbc_controller wbc_node --ros-args -p policy_config:="$PWD/policies/go2_piper/deploy.yaml"
```

示例服务调用及状态检查：

```bash
ros2 service call /wbc/set_mode legged_wbc_interfaces/srv/SetMode "{mode: 1}"
ros2 topic echo /wbc/status
```

没有反馈源时节点等待，服务不会进入 WBC。`./scripts/test_ros2.sh` 使用独立 ROS domain 和合成关节反馈执行进程间通信测试，**不代表 Isaac Sim 动力学闭环验证**。构建、安装和 colcon 日志分别位于 `build/`、`install/` 和 `log/`，测试运行日志位于 `log/runtime/ros2_tests/`；当前可执行文件依赖项目中的 ONNX Runtime 库路径，整个安装目录不是独立可搬运包。
