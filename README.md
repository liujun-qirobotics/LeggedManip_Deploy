# Go2 + PiPER RL 部署（开发中）

设计基线见 [Go2_PiPER_RL_Deploy_Design.md](Go2_PiPER_RL_Deploy_Design.md)，实际进展见 [docs/progress.md](docs/progress.md)。本项目使用系统工具链，不使用 Conda。

当前提供带可选图形窗口的 MuJoCo 仿真、C++ ONNX 策略核心，以及通过仿真 DDS 请求切换的站立、WBC、返回站立和趴下流程；完整闭环行为和硬件安全验收尚未完成。实机功能尚未实现，运行脚本会明确返回失败。依赖安装将 Unitree SDK2 和 Cyclone DDS 源码克隆至 `third_party/`，ONNX Runtime 使用官方预编译 C++ 发布包；下载包和安装库放在 `third_party/downloads/`、`third_party/installed/`，所有编译中间产物及项目程序放在 `build/`，需要 GitHub 网络、系统编译工具及预先准备的 MuJoCo SDK。

本机验证方式（可通过 `--mujoco-root PATH` 指定 MuJoCo SDK）：

```bash
./scripts/install_sim.sh
./scripts/build_sim.sh
ctest --test-dir build/sim --output-on-failure
./build/sim/simulator/mujoco_model_probe /home/ub/software/LeggedManip_Lab/mujoco/robots/go2_piper/scene.xml
./build/sim/simulator/policy_probe /home/ub/software/LeggedManip_Lab/logs/rsl_rl/go2_piper_wbc/2026-11-30_16-47-42_GO2_PIPER_WBC_4096_10000/exported/policy.onnx
./scripts/build_real.sh
ctest --test-dir build/real --output-on-failure
```

real 构建当前仅编译公共代码与 DDS 类型，不生成硬件驱动。`install_real.sh` 仅安装公共依赖，硬件专用依赖和设备驱动尚未实现。探测工具使用 XML 自身的时间步长，不等同原 Python 控制程序。

DDS 测试仅使用本机回环网卡和专用 Domain，但受限环境可能不允许枚举网络接口；需要在允许本地网络操作的环境运行。若环境中存在其他 Cyclone DDS 版本，应避免通过 `LD_LIBRARY_PATH` 覆盖项目依赖。

用户确认的真机平台为 Ubuntu 22.04 x86_64。项目计划同时支持真机本地编译和在真机运行预编译产物；两种方式尚未实现或在真机验证，详见进度记录。

当前阶段可手动验证仿真状态发布（仅本机回环、DDS Domain 1、有限步数）：

```bash
./build/sim/simulator/sim_state_publisher /home/ub/software/LeggedManip_Lab/mujoco/robots/go2_piper/scene.xml 1000
```

该命令默认不接收关节命令；显式添加 `--accept-sim-commands` 后才启用仿真专用命令和 PD。默认姿态及模型使用训练仓库的原始 MJCF。当前 Go2 消息只填充腿部位置、速度和 IMU，其他字段没有有效性标记，不能当作完整设备状态用于控制。训练配置、MJCF qpos 与旧 Python 的顺序和转换规则见 [关节顺序规范](docs/joint_order.md)；真实策略轨迹对齐尚未完成。

真机安装脚本支持自动识别 x86_64/aarch64 并准备公共依赖；缺少系统包时会通过 apt 安装，可能需要 sudo。aarch64 的发布包哈希已核对，但尚未在 ARM64 设备实测。网卡、CAN、固件和设备安全设置须根据实际硬件确认，脚本不会自动使能设备。

离线策略对齐测试：

```bash
./build/sim/controller/replay_reference policies/go2_piper/deploy.yaml tests/fixtures/wbc_reference.jsonl
```

仿真通信测试入口需要在两个终端启动，固定使用 DDS Domain 1 和回环网卡：

```bash
# 终端 1：实际训练侧 MJCF、仿真步数、允许仿真命令
./build/sim/simulator/sim_state_publisher /home/ub/software/LeggedManip_Lab/mujoco/robots/go2_piper/scene.xml 2000 --accept-sim-commands
# 终端 2：显式选择仿真测试，运行 100 个策略周期
./build/sim/controller/sim_policy_test --simulation-test policies/go2_piper/deploy.yaml 100
```

该直接测试入口使用固定任务指令，不经过仿真状态机，不包含原 Python 的墙钟预热、碰撞保护或完整的闭环行为验收，不能用于真机。sim 模式下腿部命令超时 50 ms、机械臂最多 100 ms；到期清空仿真控制量。这些值及零力矩处理仅供仿真，不是实机安全策略。

实验性仿真状态机可用 `sim_policy_test --fsm-sim policies/go2_piper/deploy.yaml 600 --request-rl` 启动，需要另行启动上述接受仿真命令的模拟器。它先进行仿真站立和机械臂准备，再根据关节误差尝试进入 RL；阈值和动作仅供实验。当前实际 MJCF 的站立准备未通过：后腿大腿关节误差超过阈值而超时。姿态稳定检查、Hold/LieDown 执行动作和交互请求仍未完成，不能用于实机。

`manifest.yaml` 记录模型、checkpoint 和配置来源及哈希；加载 `deploy.yaml` 时现在会校验同目录 manifest 内的 ONNX SHA-256，不匹配会拒绝加载。它不替代策略控制参数或证明实机安全。

仿真模型和场景存放于 [simulator/robot/go2_piper](simulator/robot/go2_piper)，场景路径及仿真参数由 [simulation.yaml](simulator/config/simulation.yaml) 配置，运行时读取。默认站立及 WBC/Hold/Lie 切换方式见 [仿真模式说明](docs/simulation_modes.md)。该流程目前仅适用于本机仿真，可选接入 Xbox 兼容手柄，未接入真机。

手柄映射及已知限制见 [遥控输入说明](docs/teleop.md)；真机部署阶段见 [真机部署规划](docs/real_deployment_plan.md)。

WBC 仿真中按住 LT+RB 进入末端姿态调整层；切层时需先将右摇杆及方向键回中。具体按键、坐标语义和只读遥控器监控方式见 [遥控输入说明](docs/teleop.md)。
