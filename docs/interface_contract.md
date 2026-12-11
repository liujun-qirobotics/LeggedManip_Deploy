# DDS 接口：当前实现状态

当前提供 IDL 和本机收发测试，不代表设备驱动、控制器或安全策略已经实现。项目内部原始话题的规划见 `Go2_PiPER_RL_Deploy_Design.md` 第 6 节，目前仅状态发布实验程序启用 `rt/lowstate` 和 `go2_piper/raw/arm_state`。

五种类型使用 Cyclone DDS 0.10.2 `idlc` 生成 C 类型支持，并链接 Unitree SDK2 配套 DDS；类型均显式标记 `@final`。`sequence_number` 对应设计文档中的 sequence；它用于排序，不提供身份认证。当前类型尚未承诺跨版本兼容，字段或语义改变须更新协议并测试。

- ArmState：六关节位置、速度、力矩及各自有效位，连接、使能、故障和能力。单位和硬件映射尚需设备确认。
- ArmCommand：六关节目标、增益、模式、有效时间及会话。当前无命令发布或硬件执行实现。
- TaskCommand：速度和末端目标各有独立有效位及有效时长，末端 frame 最长 128 字节；具体坐标系和来源仲裁仍待训练契约核对。
- RLStatus：状态与时序诊断；RLDebug：有界不超过 210 维的观测和 18 维动作/关节目标。实际观测维数须与所选模型匹配。

时间字段的 `clock_type` 数值和跨进程语义尚未定义，不能直接用于跨机器计算年龄。`SampleGuard` 使用接收端 `std::chrono::steady_clock`，显式绑定会话，拒绝非递增序号、错误会话或本地接收时间倒退；超过最大年龄判为不新鲜。它不鉴权、不管理重连/授权，也尚未接入 DDS 接收回调或设备 watchdog；会话切换只能由调用者完成额外的状态清理和安全检查后显式重置。

测试仅在 loopback、DDS Domain 193、测试专用话题验证 ArmState 和 SDK2 官方 Go2 LowState 两进程收发；QoS、真实 Go2 固件兼容、其余类型的跨进程通信和异常恢复尚未验证。

## MuJoCo 状态发布实验

`sim_state_publisher` 固定使用 Domain 1 和回环网卡，默认不接收命令；仅显式 `--accept-sim-commands` 后接收仿真低层命令；其名称映射使用统一的 FR、FL、RR、RL、joint1–joint6 顺序，旧 Python 的数组兼容转换详见 `docs/joint_order.md`。真实轨迹对照仍未完成。

机械臂位置、速度和 MuJoCo `qfrc_actuator` 仿真力矩有效；`clock_type=1` 暂定为仿真时间，`sample_time_ns` 取 MuJoCo 仿真时间。Go2 状态仅填腿部 q/dq、仿真力矩、机身 IMU、tick，其他字段的默认零值不是经过验证的硬件反馈，不可用于主动控制。默认模型零输入自由演化；仿真命令模式使用关节名称解析 actuator 及 PD，仅支持 gear 1，腿部消息 50 ms 后过期，机械臂消息携带不超过 100 ms 的有效期并检查会话与序号，过期时仿真控制量为零。LowCmd 仿真模式尚未校验 CRC；这些仿真处置不适用于真机。无确定性同步、重置/重连机制、物理限位与正式故障管理。
