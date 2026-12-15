# WBC 策略核对与迁移限制

`policies/go2_piper/manifest.yaml` 记录用户确认的 checkpoint、ONNX 策略及配置来源与哈希；加载策略配置时会核对 ONNX SHA-256。历史参考数据用于逐样本比较观测、策略输出与动作处理，不证明导出链、闭环行为或新仿真后端正确。

选定训练配置中的末端命令由 `UniformPoseWBCCommand` 产生。当前训练源码显示：x/y 相对 link0，z 使用世界高度，姿态相对 link0，四元数为 wxyz。训练快照对应源码版本和 Isaac Sim 的坐标语义仍需进一步确认，不能直接把该七维命令当成任意单一坐标系下的 Pose。

当前迁移阶段仅保留策略计算核心，尚无 Isaac Sim 状态输入、控制输出、时间同步、夹爪或相机接入。现有离线回归不构成 Isaac Sim 或机器人闭环验收。
