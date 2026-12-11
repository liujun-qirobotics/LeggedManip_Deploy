# 策略对照与限制

选定 WBC 训练配置中的末端命令源为 `UniformPoseWBCCommand`，快照记录 `link_name: link0`、`body_name: end_effector`。目前训练仓库实现中，命令的 x/y 按 link0 局部系解释，z 按世界高度解释，姿态相对于 link0，四元数为 wxyz。源码类注释称全为 base frame，但实现与注释不一致；这些是对当前本地源码的分析，训练快照对应代码的完整版本仍需追溯，不应在未核实的情况下将其转换成单一 PoseStamped 坐标系。当前仿真测试只传旧 Python 的固定原始指令，未进行坐标转换。

`tests/fixtures/wbc_reference.jsonl` 来自原 Python 的 TorchScript、PD/观测辅助函数、WBC 配置和真实 MJCF，固定初始键盘指令，采集 200 个 50 Hz tick，其中 50 tick 推理。时间预热以仿真时间 3 秒近似旧程序的墙钟 3 秒。参考 Python 使用 MuJoCo 3.11.0；部署使用 3.3.7。历史位置、速度、上一步动作和重力依旧脚本拼接为 210 维，按相同原始状态比较而非比较两套仿真闭环轨迹。

C++ 用 `replay_reference` 对每 tick 的观测、TorchScript 与 ONNX 输出、动作裁剪及目标角逐项校验（atol=1e-5、rtol=1e-4）。在该轨迹上的最大绝对误差：观测 2.86102e-6、网络动作 2.86102e-6、裁剪动作 2.86102e-6、目标角 7.15256e-7。固定命令单条轨迹不能覆盖所有姿态、命令变化、复位和物理闭环。配置和模型来源哈希见 `policies/go2_piper/manifest.yaml`。

C++ 策略核心与 MuJoCo/ROS/CAN 解耦，可在 sim/real 编译，但目前仅有 `--simulation-test` 入口；它不是正式 RL 控制状态机，也不具备实机使能、碰撞和安全处理。在线仿真以 IMU site 角速度作为机体系角速度，旧 Python 读取 freejoint qvel；已在当前 MJCF 的三个姿态和非零角速度下对照一致，更多模型与动态轨迹仍需验证。

另有 `wbc_vary_reset.jsonl` 使用 Python MuJoCo 3.3.7，覆盖速度、末端姿态变化和测试用历史重置；同一原始状态下逐项误差仍小于 3e-6。
