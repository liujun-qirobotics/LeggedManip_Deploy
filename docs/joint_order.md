# 关节顺序与原 Python 兼容规则

控制器内部、Go2 LowState/LowCmd 的腿部数组和仿真状态发布采用同一个 canonical 顺序：FR、FL、RR、RL，每条腿为 hip、thigh、calf；后接 PiPER joint1–joint6。顺序在 `interfaces/include/go2_piper/joint_order.hpp` 集中定义，模型必须按名称解析，不依赖 qpos/actuator 序号。硬件方向、零位和最终 ID 仍须通过官方 SDK 和实物只读核实。

已核对的选定 WBC 训练快照 `params/env.yaml` 的 action joint_names 为 FR、FL、RR、RL、joint.*，且 `preserve_order: true`。当前 MJCF 的自由关节后 qpos 物理顺序却是 FL、FR、RL、RR、joint1–joint6。旧 Python 直接从该 qpos 顺序读取，再对 12 条腿应用置换 `p=[3,4,5,0,1,2,9,10,11,6,7,8]`，从而输入网络的腿部排列为 FR、FL、RR、RL。

必须同时处理旧配置数组：Python 先用原始 qpos 切片顺序减 `config_wbc.yaml` 中的 `default_angles`，再重排；动作先反重排到原始切片，再逐元素与原配置 `action_scale`、`default_angles` 运算。因此要在 canonical 顺序复现旧脚本：

- `q_canonical = q_raw[p]`，`default_canonical = default_config[p]`，`scale_canonical = scale_config[p]`（6 维机械臂保持原序）。这里的 `default_config` 名称注释与实际数组使用位置冲突，不能直接按注释重新解释。
- 网络输入关节位置为 `q_canonical - default_canonical`；动作输出的最终目标为 `default_canonical + scale_canonical * clipped_action`。转回原 MJCF 执行器顺序时使用逆映射。
- 类似 kp/kd、限位和其他逐关节数组都必须声明自身的源顺序后转换，禁止仅凭配置注释推断顺序。不能将本兼容变换擅自推广为真实硬件零位或安全限位。

这些是从当前源脚本和模型静态分析得到的兼容规则，现有合成测试验证观测位置差与动作目标的等价关系；尚未完成 Python 实际轨迹采集、包含历史的 210 维观测及 ONNX 输出对照，因此不能宣称已完成策略数值对齐。若后续确认训练时真实语义与旧 Python 不同，须记录差异并分别评估，不能静默改变策略行为。
