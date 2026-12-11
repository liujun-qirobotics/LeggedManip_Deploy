# 通用遥控器输入：当前仿真实现

`teleop/` 是与具体机器人解耦的输入和按键映射库，规范化为 `RemoteState`；`xbox_input` 读取 Linux joystick 事件，`unitree_input` 只提供 Unitree SDK2 `WirelessController_` 到 `RemoteState` 的纯转换，尚未订阅真机话题或验证原配手柄。`sim_mode_controller` 在自身线程中轮询 Xbox，不引入 ROS 2，也不让手柄直接发布 LowCmd。仿真控制器与 MuJoCo 之间仍使用 DDS，模式服务也可独立使用。

## 当前仿真映射

配置在 `config/teleop.yaml`；组合键是暂定的仿真映射，不是宇树原配手柄按键兼容性结论。

| 控件 | 仿真作用 |
|---|---|
| L1/LB + Y | 从站立请求 WBC，仍须通过状态机就绪条件 |
| L1/LB + A（WBC 或准备阶段） | Hold：退出或中止 WBC；WBC 先渐减速度，再过渡到站立 |
| L1/LB + A（已到达 Hold） | Lie：从站立过渡至趴下；先松开组合键，再次按下 |
| L1/LB + X | 从趴下返回站立 |
| 左摇杆上/下 | WBC 前进/后退速度 |
| 左摇杆左/右 | WBC 左右平移速度 |
| 右摇杆左/右 | 默认层 WBC 转向；切换时由加速度限幅渐变 |
| 按住 L2/LT + 右摇杆上下 | 增减末端 x 目标 |
| 按住 L2/LT + 右摇杆左右 | 增减末端 y 目标 |
| 按住 L2/LT + 方向键上/下 | 增减末端世界 z 目标 |
| 按住 L2/LT + R1/RB + 右摇杆上/下 | 调整末端相对姿态 pitch |
| 按住 L2/LT + R1/RB + 右摇杆左/右 | 调整末端相对姿态 yaw |
| 按住 L2/LT + R1/RB + 方向键左/右 | 调整末端相对姿态 roll |
| 按住 L2/LT + X | 张开仿真夹爪（松开后保持目标） |
| 按住 L2/LT + B | 闭合仿真夹爪（松开后保持目标） |

LT 机械臂层中右摇杆不再控制转向，转向目标渐变到零；左摇杆仍控制平移。按住 LT+RB 时只调整相对 link0 的姿态，不调整位置；松开后保持最后的姿态目标。为避免切层时仍推着摇杆而误触发其他功能，切换到行走、位置或姿态层后必须先将右摇杆和方向键回中，才重新响应该层操作。姿态采用 RPY 增量并输出策略要求的 wxyz 四元数；速率及每轴仿真限幅由 `arm_rpy_rate/min/max` 配置，默认每轴 ±0.5 rad。这是保守的仿真实验范围，不是设备限位或碰撞保护。末端目标使用训练代码中的混合语义，xyz 限制采用训练命令的范围，仅供仿真，不是物理安全范围。速度/位移率、死区、组合键可在 yaml 中调整；Xbox 数字按键及轴的物理编号当前采用官方 Unitree MuJoCo Xbox 示例惯例，尚未由操作者逐项校准当前手柄。程序启动时要求按键先全部松开，避免插入时误触发组合键。

每次进入 WBC 时末端位置目标由 `simulator/config/simulation.yaml` 的 `controller.initial_ee_pose` 设置，默认 `(0.450, 0, 0.578)`；这里沿用训练侧混合坐标语义：x/y 相对 link0，z 为世界高度；它是策略目标，并不保证实际末端瞬间到达。默认场景的双指独立于策略，通过仿真 DDS 命令及 PD 控制；默认目标从初始零位渐变到张开 `[0.03, -0.03]` 或闭合 `[-0.006, 0.006]` m，夹爪参数由同一 YAML 的 `gripper` 节设置，不用于真机。LT+RB 姿态层禁用夹爪组合键，LT+X 和 LT+B 同时按下时不改变目标。只有 WBC 接受夹爪输入，退出 WBC 后保持已有目标。显式选择没有活动手指关节的旧模型时不能使用夹爪。

当前仿真满杆指令范围为前后 ±1.0 m/s、左右 ±0.6 m/s、转向 ±1.0 rad/s，对齐所选训练快照 `base_velocity.limit_ranges` 的范围；快照中 `base_velocity.ranges` 的初始采样范围三轴均为 ±0.2。该策略在本模型上对 0.2 m/s 持续前进命令曾出现停步，更大的指令范围不保证实际速度跟踪精度。

手柄节点断开（例如 Linux 设备返回 HUP）时，清零任务速度；若处于 WBC 或准备进入 WBC，仿真请求返回站立。文件描述符关闭后不自动重新连接，需重启仿真程序。Linux joystick 接口在摇杆静止时不持续产生事件：接收器仍枚举但无线手柄断开时，本实现不能仅凭无事件可靠判断断链，不能将其用于真机 watchdog。

## 手柄只读校准

先停止仿真和其他可能读取手柄并执行控制的程序，连接手柄，确认 `/dev/input/by-id/` 下的 joystick 设备路径。以下工具只读设备，不发送控制指令，也不会修改配置：

```bash
./scripts/build_sim.sh
./build/sim/teleop/gamepad_calibrate /dev/input/by-id/替换为实际设备-joystick config/teleop.yaml 60
```

启动时让摇杆回中、扳机松开，记录各轴带 `init` 标记的原始值；然后逐个按键、移动各轴至两端、完整按下并松开两个扳机，记录对应 `axis` / `button` 编号、方向和结束时输出的轴范围。Ctrl+C 可提前结束。根据记录人工修改 `config/teleop.yaml`：

- `xbox.axes` 和 `xbox.buttons`：填入各控件的 Linux joystick 事件编号。
- `xbox.calibration.stick_center/min/max`：按 LX、LY、RX、RY 顺序填写中位和两端原始值；每轴要求 min < center < max。
- `xbox.calibration.trigger_min/max`：按 LT、RT 顺序填写松开和按到底的原始值，当前要求按下时原始值增大。
- 如摇杆归一化后的方向与期望相反，可调整 `simulation.axis_signs` 中相应的符号；`simulation.deadzone` 用于抑制中位附近的轻微漂移。

重跑校准工具并检查归一化输出，随后才启动仿真，低速逐项检查；更改配置需重启控制器。当前飞智手柄的实际编号、方向及范围尚未逐项验证；若扳机按下时原始值减小，现有扳机配置不支持反向范围，需要进一步适配。

## 启动

当前设备只读探测到 `Microsoft X-Box 360 pad` 兼容模式，持久路径指向飞智设备：

```bash
./scripts/build_sim.sh
./scripts/run_sim.sh --gamepad /dev/input/by-id/usb-Flydigi_Flydigi_Dune_Fox_5F6A6780-joystick
# 另一终端：当前 FSM、推理次数及任务目标
env -u LD_LIBRARY_PATH ./build/sim/controller/sim_mode_client status
```

设备节点和权限以目标机器为准；`gamepad_probe DEVICE` 只读显示当前中位状态，不发送任何控制指令。无手柄时仍可不传 `--gamepad`，使用仿真模式服务。仿真启动仅保持站立，不自动进入策略。

## 尚未实现

已新增 `build/real/teleop/unitree_remote_monitor` 只读工具，基于固定 SDK2 示例订阅 `rt/wirelesscontroller` 并输出归一化状态；只在调用时按显式参数连接，不发布电机命令、不申请或释放官方服务。示例（`IFACE` 必须替换为实际网卡；没有设备时不要运行）：

```bash
./scripts/build_real.sh
env -u LD_LIBRARY_PATH ./build/real/teleop/unitree_remote_monitor --read-only --interface IFACE --seconds 10
```

监控程序已用本机回环 Domain 193 的模拟消息测试，未连接真机。不同固件是否发布该话题、QoS 与位编码均须现场只读验证；真实手柄流尚未接入真机控制器。真机控制权交接、任务来源仲裁、真实网络/手柄断链检测及物理安全逻辑尚未完成。特定的宇树原生动作不能与 WBC 同时抢占相同关节；验收与交接规划见 `docs/real_deployment_plan.md`。
