# 开发进度

## M0：资产调查（进行中，2026-12-10）

- 用户确认导出模型来源为 `logs/rsl_rl/go2_piper_wbc/2026-11-30_16-47-42_GO2_PIPER_WBC_4096_10000/model_9999.pt`；此来源为用户提供，尚未从导出日志独立验证。
- 训练仓库 `/home/ub/software/LeggedManip_Lab` 当前 HEAD：`dd319c5359088cb57c705ecc733982f790207737`，工作区有未提交修改；不得将当前 HEAD 等同于训练时 commit。训练目录包含 `git/LeggedManip_Lab.diff` 及 `params/`，需继续核对训练时源码和末端指令坐标系。
- checkpoint SHA-256：`7093c9de3e8583c3cc95f46ccb1c7ae414a49e0043858d20be06d509bb2bba26`。
- exported `policy.onnx` SHA-256：`4b22c59e67ccc05a9e28cad3489e87083d4041d323909d96d6dbf00dec5f03cc`；Python ONNX Runtime 1.23.2 读取的输入 `obs float[1,210]`，输出 `actions float[1,18]`。
- exported `policy.pt` SHA-256：`08cc54b9909630190d94e85c2746f2987741e53bf65867480c3cf8e5128f63fb`；与 `mujoco/deploy/policy/go2_piper/wbc/policy.pt` 内容一致。ONNX 与 TorchScript 输出一致性尚未验证。
- `params/env.yaml` SHA-256：`012b0fbad0782a753168440cc7bf9f898e90042cf1c2489e4cd9441962c426d1`；`params/agent.yaml`：`b18a6f18c1d2037242e35ba11d91187cb54f33cc82e7529f91e39174ae2f9a4b`。
- `mujoco/robots/go2_piper/scene.xml` SHA-256：`8c3d4e1c6ea9b354cb99fdda6a45aec8344127cc4d1b7020e00284dd81761e81`；这是入口文件的哈希，不覆盖 include 和 mesh 资源。原 Python 运行时将 XML 的 0.002 s 步长改为配置中的 0.005 s。
- Ubuntu 22.04.5 x86_64、GCC 11.4、CMake 3.22.1；本地 MuJoCo 3.3.7 模型加载并步进成功。尚未验证该版本与 Python 基线的闭环一致性。
- 不使用 Conda。系统 Python 的 onnx 导入存在 protobuf 冲突，系统 Python 未找到 torch；离线对照环境尚未配置。

## M1：工程基础（进行中）

- 新增 `CMakeLists.txt`、`CMakePresets.json`、`.gitignore`、`interfaces/include/go2_piper/`、`simulator/`、`tests/` 和 `scripts/` 六个入口及共享库。
- 仿真当前仅提供 MuJoCo 模型探测，不包含模拟器 DDS 桥、控制器或 RL。`run_*` 和未实现的安装功能明确失败；真实安装逻辑、依赖锁和 real 驱动尚未实现。`build_real.sh` 目前只构建公共测试，不代表实机模块完成。
- `./scripts/build_sim.sh`、`ctest --test-dir build/sim --output-on-failure`：构建成功，2/2 测试通过。
- `./scripts/build_real.sh`、`ctest --test-dir build/real --output-on-failure`：构建成功，1/1 测试通过；构建不查找 MuJoCo。
- `./build/sim/simulator/mujoco_model_probe /home/ub/software/LeggedManip_Lab/mujoco/robots/go2_piper/scene.xml`：MuJoCo 3.3.7，nq=25、nv=24、nu=18，按 XML 步长 0.002 s 成功步进一次。

## M2：DDS（未完成）

本机初步搜索未发现 Unitree SDK2 与 ONNX Runtime C++ 开发包。发现 ROS Humble 下 `idlc`，但其动态加载的 `libddsc.so.0` 来自 `/home/ub/sdk/qi_sdk_install`；这不能证明与 SDK2 兼容。须先确定并固定 SDK2、Cyclone DDS、生成工具的来源、版本、许可证和 ABI，再实现 IDL、官方 Go2 消息和两进程 round-trip，不能以现有混合库冒充验证结果。

## 下一步

核对训练时保存的差异与策略语义；固定并安装/验证不依赖 Conda 的 SDK2、DDS、ONNX Runtime C++；完成 M1 的真实安装逻辑及 M2 DDS 通信；之后进入 M3 仿真桥接。硬件配置和设备访问均未进行。

## 2026-12-10：依赖安装与 DDS 增量

- 根据用户要求，官方源码克隆并固定：Unitree SDK2 `2.0.2` / `811bc77cdcffb4691d4b40172f9a57857bf6cffb`；ONNX Runtime `v1.23.2` / `a83fc4d58cb48eb68890dd689f94f28288cf2278`。额外固定 Cyclone DDS `0.10.2` / `9995905bce6c4cf9f740d6438bbf7fcfd1c83dfd`，用于生成与 SDK 内置 0.10.2 类型支持兼容的代码。上游来源、版本和 ONNX 发布包校验值在 `cmake/Dependencies.lock`。
- SDK2 的发布物包含预编译库和 Cyclone DDS；安装到 `.deps/unitree_sdk2`。ONNX Runtime C++ 使用 Microsoft 同版本 CPU 发布包，SHA-256 与 GitHub 发布信息一致。源码克隆和发布包均在 `.deps`，不使用 Conda。自动安装目前仅支持已验证的 Ubuntu 22.04 x86_64，不安装系统包或修改 shell 环境。MuJoCo 仍使用明确指定的现有 SDK。
- Cyclone DDS 生成器单独构建，禁用共享内存并在构建/生成时清除 ROS 的库搜索环境；测试程序实际使用 SDK2 自带的 `libddsc.so.0`。构建生成器时原环境混入 ROS 的 iceoryx/DDS 库曾导致失败，隔离后成功；这不是对所有 ROS/SDK ABI 组合的兼容性声明。
- `scripts/install_sim.sh` 完成安装；再次运行跳过源码克隆和依赖构建，并重新校验 ONNX 归档。`scripts/build_sim.sh` 编译成功。新增 C++ `policy_probe`：指定的实际 ONNX 模型正确加载，输入 `obs [1,210]`、输出 `actions [1,18]`，零输入推理输出有限；该检查不代替真实轨迹的 ONNX/TorchScript 数值对照。
- `interfaces/dds/idl/ArmState.idl` 使用固定 IDL 生成器生成类型支持；`dds_arm_state_roundtrip` 使用两个独立进程、本机回环、独立 DDS Domain 193 和测试专用 topic，检查版本、序号、关节值及有效位。禁用组播并显式配置本机发现；受限 sandbox 中网络接口枚举失败，允许本机回环后运行该测试通过（5.02 秒）。未连接机器人。
- `env -u LD_LIBRARY_PATH ldd` 确认测试加载 `.deps/unitree_sdk2/lib/libddsc.so.0`、模型检查程序加载 `.deps/ort/lib/libonnxruntime.so.1`。real 构建仍只构建公共测试，`ctest --test-dir build/real --output-on-failure` 1/1 通过。
- 变更：`cmake/Dependencies.lock`、`scripts/install_sim.sh`、`scripts/lib/common.sh`、`simulator/CMakeLists.txt`、`tools/cpp/policy_probe.cpp`、`interfaces/dds/idl/ArmState.idl`、`tests/CMakeLists.txt`、`tests/test_dds_roundtrip.cpp`、`CMakeLists.txt`、README 和第三方声明。
- 未完成：其余 DDS 消息、Unitree 官方消息的收发适配与 QoS 互操作、序号/过期/重连处理、策略真实观测一致性、安装损坏恢复、真实硬件模式安装与仿真桥接。M1/M2 仍在进行，当前不能启动完整仿真。依赖脚本依赖外部 GitHub 网络和预装的编译工具/系统库。

## 2026-12-10：第三方源码位置调整

根据用户要求，已将已克隆的官方源码从 `.deps/src/` 移至 `third_party/unitree_sdk2/`、`third_party/onnxruntime/` 和 `third_party/cyclonedds/`，安装脚本也已改用这些位置。以上先前记录中“源码克隆在 `.deps`”已不再适用。`.deps/` 保留的是下载归档、已安装的依赖库及工具；清除了依赖自身过时的 CMake 构建缓存，不影响已安装产物。迁移后再次运行 `scripts/install_sim.sh` 成功并核对了三个源码仓库的固定 commit。

## 2026-12-10：真机平台及交付方式需求

用户确认真机计算机为 Ubuntu 22.04 x86_64，要求同时支持：

1. 真机本地编译：提供可复现的依赖安装、CMake 配置、源码与开发依赖，`build_real.sh` 不查找或链接 MuJoCo/GLFW，默认不访问硬件或使能机器人。
2. 运行预编译程序：提供独立的部署产物、策略与必需的运行时动态库及许可说明，明确库搜索路径和版本；运行不要求源码仓库、编译器、开发头文件、IDL 生成器或 Conda。

两种方式均须在目标真机环境或可复现的同平台干净环境分别验证 ABI、依赖、只读启动和不含仿真库。操作系统和架构一致不保证 glibc、libstdc++、驱动和固件兼容。当前两种真机交付方式均尚未实现或验证；`install_real.sh` 仍明确报未实现，`build_real.sh` 目前只编译公共测试。Go2/PiPER 设备权限和安全参数未确认，保持只读，不发送主动命令。

## 2026-12-10：DDS 接口增量

- 新增 `ArmCommand`、`TaskCommand`、`RLStatus`、`RLDebug` IDL，连同已有 `ArmState` 在 sim/real 构建生成类型支持；TaskCommand 为两个独立分量提供各自的有效时间。实现和限制见 `docs/interface_contract.md`。
- 新增 `SampleGuard` 和测试：显式绑定会话、检测重复/倒序、接收时间回退和超时。它尚未接入实际 DDS 回调或设备 watchdog，不能当作安全功能完成。
- `install_real.sh` 已复用 sim 的公共依赖安装，不访问硬件。ONNX 使用官方 C++ 发布包，不再要求安装时克隆其源码；本项目此前已有的源码仓库不被移除。硬件驱动与设备专用依赖仍未实现。
- `./scripts/build_sim.sh` 和 `./scripts/build_real.sh` 成功，均生成五类 IDL。`ctest --test-dir build/real --output-on-failure`：2/2 通过。允许本机回环网络的环境中 `ctest --test-dir build/sim --output-on-failure`：5/5 通过，包括 ArmState 和官方 Go2 LowState 两个双进程收发测试；使用测试专用话题，未连接实机。默认受限沙箱不允许枚举网络接口，不能用沙箱内的失败推断 DDS 通信故障。
- `build/real/CMakeCache.txt` 未发现 MuJoCo 或 GLFW；real 当前没有硬件可执行程序，因此不能据此声称已验证真实硬件程序的链接隔离。
- 仍待：Go2 实际适配器和其他消息通信、QoS 与异常/重连测试、实际安全状态机、MuJoCo 桥和控制器；本阶段不能进行真机运动。

## 2026-12-11：目录整理与仿真状态发布

- 按用户要求，`.deps/` 已移除；第三方源码在 `third_party/`，下载包在 `third_party/downloads/`，依赖安装文件在 `third_party/installed/`，依赖和项目编译中间产物在 `build/`。脚本与 CMake 已改用新路径，两种安装检查及构建重新通过；安装和构建不使用 Conda。
- 新增 `sim_state_publisher` 与 MuJoCo 名称映射：解析 18 个具名 hinge 及 IMU 传感器，使用 0.005 秒步长，回环 Domain 1 上发布 Go2 LowState 和 ArmState，有限步运行，不接收命令。仅发布 q、dq 与 IMU；未填的 Go2 消息字段默认值不能冒充真实反馈。见 `docs/interface_contract.md` 的限制。
- 新增轻量模型 fixture 及映射测试、双进程状态发布测试。fixture 和训练仓库实际 MJCF 的关节地址测试通过；允许本地回环后，对实际 MJCF 运行 1000 步并收到两路状态，成功退出。
- 重要待核对：模型 XML 的 qpos 遍历顺序为 FL/FR/RL/RR，原部署配置注释写 FR/FL/RR/RL，原 Python 又直接使用 qpos 切片。当前按名字形成配置所列顺序，不能在未做 Python trace 比较前宣称与策略输入一致。
- 仍未实现仿真命令订阅、执行器映射与 PD、控制器、策略 trace 对齐、FSM 和闭环。当前状态程序无法完成仿真部署验收。

## 2026-12-11：双架构依赖与关节顺序规范

- `install_real.sh` 自动检测 Ubuntu 22.04 主机 x86_64/aarch64，通过 apt 安装缺失的系统开发包，复用固定版本 Unitree SDK2 和 Cyclone DDS，选择对应架构的官方 ONNX Runtime CPU 包并验证 SHA-256；安装仅准备软件，不配置网卡、CAN 或使能设备。
- x86_64 在本机执行安装和构建测试通过；aarch64 分支的官方发布包已下载并验证 SHA-256，SDK2 仓库提供 aarch64 库，但尚未在 ARM64 机器上执行编译或运行。架构不一致的现有 SDK 安装会被拒绝。
- 统一 canonical 顺序、名称、原 Python raw 数组映射及数组转换规则，见 `docs/joint_order.md`。选定 WBC 训练配置明确 action 顺序 FR/FL/RR/RL，MJCF qpos 为 FL/FR/RL/RR；旧脚本默认角和缩放数组按照 raw 下标使用。测试验证重排前后的位置差和目标等价；真实轨迹和完整 210 维观测对齐仍待完成。

## 2026-12-11：前三步实施增量

- 策略资产：按用户确认来源复制 `policy.onnx` 并从 WBC 原配置生成 canonical 顺序 `deploy.yaml` 和来源清单。新增 C++ 配置加载、term-major 三帧 ObservationBuilder、ONNX Runtime PolicyRunner、动作裁剪和目标转换；sim/real 公共构建均包含该库。
- 离线参考：`tools/export_reference_trace.py` 使用训练侧原 Python helper、TorchScript、MJCF、配置采样 200 tick，其中 50 tick 推理；为了离线复现使用固定初始命令和仿真时间预热，参考 MuJoCo 3.11.0，与 C++ 的 3.3.7 不同。`replay_reference` 同一原始状态逐项对比观测、TorchScript/ONNX、裁剪和目标角：最大绝对误差依次为 2.86102e-6、2.86102e-6、2.86102e-6、7.15256e-7。此轨迹不能证明闭环轨迹相同或覆盖所有输入。
- 仿真模式：显式 `--accept-sim-commands` 开启 DDS LowCmd/ArmCommand 和 PD；默认状态发布保持不接受命令。actuator 通过 joint name 和 transmission 解析，要求 gear=1；单元测试逐一激励 fixture 的 18 个关节并观察运动；回环 DDS 集成测试检查腿部和机械臂响应。腿部仿真命令超时 50 ms；机械臂最多 100 ms、检查会话/序号，超时仿真控制为零；不用于硬件。
- 测试控制器：`sim_policy_test --simulation-test` 固定隔离到 loopback Domain 1，等待状态后 50 Hz 推理并发布仿真命令；实际 MJCF 上完成 100 tick 通信。该测试未实现 FSM、原 Python 墙钟预热、可变任务命令、物理安全、稳定站立或轨迹跟踪验收。
- 验证：仿真测试 13/13，真机公共构建测试 5/5；构建隔离检查中 `build/real/controller/replay_reference` 链接 ONNX Runtime，未发现 MuJoCo/GLFW。所有网络测试为 loopback，未连接机器人。
- 任务帧：当前训练仓库 WBC 命令实现呈 link0 x/y、世界 z、相对 link0 的姿态的混合语义，与其类注释不一致；训练时源码版本与更多命令轨迹仍待核对，见 `docs/policy_validation.md`。
- 待完成的前三步验收：更多实际输入与 reset trace、MuJoCo 3.3.7 同版本对照、仿真命令过期/重连的端到端测试、完整模型逐关节响应、在线 IMU 与旧 qvel 语义核对、正式配置错误/模型 hash 验证。后续 FSM、闭环行为与真机功能均未完成。

## 2026-12-11：追加验收与仿真状态机

- `manifest.yaml` 保存模型/checkpoint/训练配置来源和 SHA-256；`PolicyConfig::Load` 现在强制读取同目录 manifest 并核对 ONNX 文件 SHA-256，缺失或不匹配拒绝加载。`policy_hash_mismatch` 验证错误哈希被拒绝；来源记录本身不证明 checkpoint 与导出之间的关系。
- 使用临时安装到 `/tmp` 的 Python MuJoCo 3.3.7 和训练侧 TorchScript 生成 `wbc_vary_reset.jsonl`，包含速度变化、末端姿态变化以及第 100 tick 的人工历史/动作重置。该重置为测试扩展，原 Python 主循环没有 reset 功能。200 tick / 50 次推理，观测、动作、裁剪及目标误差均小于 3e-6；并不代表 3.3.7 的 Python/C++ 闭环轨迹已比较。
- 模拟超时与新会话测试：状态消息的力矩来自 MuJoCo `qfrc_actuator`；DDS 命令中断后模拟力矩变为零，机械臂不同 session 被拒绝。此逻辑仅供仿真，机械臂新 session 目前必须重启仿真器才可接收，尚无正式重连和复位协议。
- 实际 Go2 + PiPER MJCF 单关节测试：每次重置后在无重力、较高初始高度和关节范围中点，依次施加 18 个仿真关节目标，全部沿目标方向运动。这不证明地面站立或控制参数适用于硬件。
- IMU 检查：在 actual MJCF 上分别测试三个姿态和非零角速度，imu_quat/gyro 与旧 Python 的自由关节 qpos/quaternion、qvel angular 分量一致，限于当前模型和采样条件。
- 新增 `SimFsm` 状态与转移，覆盖 Passive、StandUp、ArmReady、RLControl、Hold、LieDown、Fault 的转换、授权/反馈失效及故障复位；`sim_policy_test --fsm-sim ... --request-rl` 显式请求仿真准备和 RL，进入站立、机械臂准备及 RL 后才按各阶段输出。准备阶段的插值时长、关节阈值及超时仅为仿真实验值；Hold/LieDown 执行动作、姿态稳定性判断、交互事件、安全检查和正式 FSM 集成尚未完成。
- 实际 MJCF 上执行 FSM 准备：进入 StandUp 后 8 秒超时，未进入 RL。两条后腿大腿关节反馈约 0.739 rad，目标 1.000 rad；未放宽 0.15 rad 判据。该结果可能受姿态、负载、接触和 PD 动态等影响，尚未确定根因，需继续分析。
- 本轮 `ctest --test-dir build/sim --output-on-failure` 19/19 通过（需本地回环网络），`ctest --test-dir build/real --output-on-failure` 8/8 通过。通过的 FSM 集成测试覆盖启动准备路径，不代表实际模型的站立或 RL 闭环验收通过。未连接真机。

## 2026-12-11：仿真起立问题诊断

- 新增 `stand_diagnostic` 离线对照，在实际 MJCF 中分别比较原重力/零重力及启动自由演化时间；精确条件和结果见 `docs/stand_diagnostics.md`。8 秒时正常重力下后腿大腿约 0.742 或 0.828 rad（目标 1.0），零重力约 1.0 rad；原重力下采样控制量低于 actuator 上限。无自由演化的对照出现后大腿及机械臂接触地面、机身 `up_z=-0.111`；自由演化 0.5 秒后机身 `up_z=0.991`，但仍有后腿误差和机械臂内部接触。
- 在 `--fsm-sim` 准备完成条件中增加机身朝向、角速度和连续稳定 0.5 秒检查，测试覆盖侧倒、过快旋转、关节误差和稳定定时。相关数值仅为仿真实验条件，不用于实机。
- 实际 MJCF 的 DDS 状态机复测仍在 StandUp 8 秒超时，`up_z=-0.1112`，未进入 RL；未放宽关节或姿态要求。尚未得到可靠的仿真站立轨迹。
- `ctest --test-dir build/sim --output-on-failure`：20/20；`ctest --test-dir build/real --output-on-failure`：9/9。仿真 DDS 测试使用本机回环。测试全部通过不代表起立行为验收通过。

## 2026-12-11：按请求调整仿真初始姿态和切换流程

- `--initial-stand` 初始化四足至 Unitree SDK2 2.0.2 Go2 官方示例 `_targetPos_2=[0,0.67,-1.3]` ×4，PiPER 全零；仿真基座高度取 WBC 快照 0.35 m，等待腿臂首个仿真命令后才开始物理步进。`sim_mode_controller` 初始保持姿态，不推理，等待 DDS 仿真请求。
- 新增仿真 request/response、`sim_mode_client`（status/rl/hold/lie/stand）。rl 从实时反馈平滑过渡至训练默认角并准备好后进入 WBC；关节目标和增益在进入策略后继续平滑混合。hold 从 WBC 返回官方示例站立及臂零位。lie 从 WBC 发起时先经过并确认站立，再以示例 `_targetPos_3` 作为仿真趴下目标。运行入口 `run_sim.sh` 为 headless，仅监听本机 Domain 1。
- 仿真中分别尝试了训练腿部 PD 和官方示例的 kp=60/kd=5：训练 PD 保持初始站姿时后腿静差约 0.35 rad，RL 请求被拒绝。随后改为站立/准备使用官方示例腿部增益，进入 WBC 后平滑变为训练增益；actual MJCF 完整模式切换自动化通过。该结论仅适用于当前模型和有限测试，不能作为实机增益依据。
- 自动化 `sim_mode_workflow`：启动站立且推理计数为零→明确请求 WBC→Hold 返回站立→再次请求 WBC→Lie 先返回站立再趴下；测试在配置 `GO2_PIPER_TEST_SCENE` 指向本地原始 MJCF 后启用。仿真测试 22/22，real 公共测试 10/10；`run_sim.sh` 的服务就绪、初始状态及零推理计数另行验证通过。
- 仍未实现手柄或 ROS 2 service，当前是仿真 DDS 请求/响应；固定任务目标、无图形界面，缺少碰撞/接触力/机身高度评估、真机驱动和安全流程，详见 `docs/simulation_modes.md`。

## 2026-12-11：遥控输入和真机规划

- 新增 `docs/real_deployment_plan.md`：原生服务只读、控制权人工交接、PiPER/Go2 只读、shadow inference、设备安全、联合 WBC 和归还原生控制的阶段及待确认项。尚未操作真机。
- 新增通用 `teleop/`：统一 RemoteState、Xbox Linux joystick 适配、Unitree SDK2 WirelessController 纯转换和可配置映射。遥控输入作为仿真控制器内模块，非独立低层命令源；真机遥控器订阅和控制权管理未实现。
- 仿真可选 `run_sim.sh --gamepad DEVICE`。试验按键 L1+Y/B/A/X 分别请求 WBC/Hold/Lie/Stand；WBC 中左摇杆控制平移、右摇杆横向控制 yaw，按 LT 进入机械臂层以右摇杆及方向键控制末端 xyz。坐标转换采用已记录的训练混合语义，末端姿态暂不支持手柄调整；切层 yaw 速度按配置加速度限制渐变。
- 系统识别到飞智手柄 Xbox 兼容设备 `/dev/input/by-id/usb-Flydigi_Flydigi_Dune_Fox_5F6A6780-joystick`；只读 probe 显示中位和按键均为零；带手柄启动仿真后 status 为 Stand、policy_ticks=0。尚未人工逐项按键或摇杆校准。
- 可重复测试：`teleop_mapping` 比较合成 Xbox/Unitree 归一化状态、组合键边沿、LT 层、断连及非法数值；`gamepad_sim_integration` 使用模拟 joystick 事件和实际 MJCF 在回环域验证 WBC 显式请求、速度、末端 xyz 及节点断连恢复站立。仿真全部测试 24/24，real 公共构建测试 11/11。网络测试只使用回环，无硬件命令。
- 限制：Linux joystick 静止时无心跳，接收器仍保持连接但无线手柄离线时不可可靠识别；设备 HUP 后不自动重连。上述处理仅作仿真，不满足真机失联保护。真实宇树遥控器话题/映射、官方服务按键冲突、硬件安全和授权交接仍待只读验证。

## 2026-12-11：末端姿态遥控和真机只读观察

- 仿真手柄新增 LT+RB 姿态层：右摇杆上下为 pitch、左右为 yaw，方向键左右为 roll；LT 单独按住仍控制位置。姿态为相对 link0 的 RPY 增量，输出策略 wxyz 四元数，松开保持。config 可配置速率和范围，默认 ±0.5 rad 为仿真测试参数，不是硬件安全限制。
- 行走/位置/姿态切层后要求右摇杆及方向键回中，再响应新层输入；防止跨层时沿用尚未释放的摇杆。左摇杆仍可控制平移，LT 期间 yaw 速度按限制渐变至零。
- `teleop_mapping` 验证层映射和回中门控，`teleop_orientation` 验证四元数顺序、模长、限幅与释放保持；`gamepad_sim_integration` 在实际 MJCF 上通过模拟 joystick 事件验证姿态、位置保持、释放与断连。当前手柄的实际每个键位和方向尚未人工验证。
- real 构建新增 `unitree_remote_monitor --read-only --interface IFACE`，按 SDK2 2.0.2 官方示例只订阅遥控器 DDS，不发布低层命令、不申请/释放运动服务；Domain 默认 0，也可显式指定。仅在 Domain 193 / lo 下用模拟 SDK 消息测试通过，未连接真机，实际话题和固件兼容性未知。清除 LD_LIBRARY_PATH 以防本机其他 DDS 版本串入。
- `ctest --test-dir build/sim --output-on-failure` 在允许本机回环且启用本地实际模型条件下 25/25；real 公共/回环测试 15/15。没有真机或真实原配遥控器的测试结果。

## 2026-12-11：仿真窗口与手柄校准工具

- 新增独立 MuJoCo 图形窗口，仿真发布器可选发布仅限回环的可视化状态，窗口不发送控制命令。默认 `run_sim.sh` 启动图形窗口；`--headless` 可完全关闭图形进程和可视化发布。无头安装、构建可排除 GLFW 开发依赖。
- 新增只读 `gamepad_calibrate`，报告 Linux joystick 原始编号、取值范围和归一化值；Xbox 轴、按键编号和摇杆/扳机范围现可在 `config/teleop.yaml` 配置。工具不自动改配置、不发布控制命令。当前系统未识别到实体手柄，尚未完成实物逐项校准。
- 本地实际 MJCF 下图形窗口已显示并确认启动仍处于 Stand、推理次数为零；无头构建及启动检查通过。仿真全套 27/27 测试通过；最后一次校准代码调整后重新通过遥控映射、姿态、校准工具、模拟手柄集成及图形接收测试。real 公共/本地回环测试 16/16，未连接或控制真机。
