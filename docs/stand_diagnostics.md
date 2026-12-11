# Go2 + PiPER 仿真站立诊断（2026-12-11）

## 方法

`stand_diagnostic` 使用训练侧原始场景、部署策略配置及 MuJoCo 3.3.7；不是 DDS 闭环或硬件测试。每次从 MJCF 初始状态开始，以 5 ms 物理步长运行：先无控制自由演化指定时间，然后以 2 秒插值将腿部目标从反馈过渡到 WBC 默认角，并以训练配置的 PD 增益保持到 8 秒。机械臂目标保持启动时关节位置。模型、增益和姿态均未修改；唯一对照变量是自由演化时间和是否启用重力。`up_z` 是机身竖直轴在世界竖直方向上的分量，1 为正向竖直，0 附近为侧倒。

复现：

```bash
./scripts/build_sim.sh
mkdir -p build/diagnostics
MODEL=/home/ub/software/LeggedManip_Lab/mujoco/robots/go2_piper/scene.xml
./build/sim/simulator/stand_diagnostic "$MODEL" policies/go2_piper/deploy.yaml normal 0 > build/diagnostics/stand_delay0.csv 2> build/diagnostics/contacts_delay0.txt
./build/sim/simulator/stand_diagnostic "$MODEL" policies/go2_piper/deploy.yaml normal 0.5 > build/diagnostics/stand_gravity.csv 2> build/diagnostics/contacts_delay05.txt
./build/sim/simulator/stand_diagnostic "$MODEL" policies/go2_piper/deploy.yaml zero 0.5 > build/diagnostics/stand_zero_gravity.csv 2> build/diagnostics/contacts_zero.txt
```

## 结果

| 条件 | 8 秒后机身高度 | up_z | 两个后腿 thigh 角度（目标 1.0 rad） | 接触和现象 |
|---|---:|---:|---|---|
| 正常重力，无自由演化 | 0.333 m | -0.111 | 0.742 / 0.742 rad | 后大腿和机械臂 link2 接触地面，机身未保持直立 |
| 正常重力，自由演化 0.5 s | 0.274 m | 0.991 | 0.829 / 0.828 rad | 四个 calf 与地面接触，并存在 link2/link5 接触；后腿关节尚未进入 0.15 rad 阈值 |
| 关闭重力，自由演化 0.5 s | 0.497 m | 0.994 | 约 1.000 / 1.000 rad | 无接触，关节接近目标 |

正常重力下，8 秒时后腿大腿控制量约 5.1–7.8 N·m，低于对应 actuator 的 ±23.7 N·m 控制范围。重力/接触和初始化时机显著影响该插值控制，但这些对比不足以证明唯一根因，也不能证明某个增益或偏置就能在真实机器人上安全使用。

## DDS 状态机复测

实际场景使用独立 DDS 进程，状态机在 StandUp 后 8 秒超时；一次记录中 `up_z=-0.1112`，后腿 thigh 分别为 0.7394、0.7396 rad。没有进入 RL。新增仿真就绪判断同时要求关节误差、机身朝向、角速度和连续稳定时间满足条件；这些阈值仅用于仿真实验，不是实机安全参数。原先仅凭关节误差判断准备完成不充分。

下一步应研究受控初始姿态、支撑/接触与仿真起立轨迹，并分别评估机械臂相对机身的碰撞风险；不得仅放宽关节阈值使测试通过。当前尚无机身高度/接触力验证，也未完成起立轨迹的行为验收。
