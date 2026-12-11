# Go2 + PiPER 全身强化学习部署框架 — 开发设计与实施规格书

> 项目建议名称：`Go2_PiPER_rl_deploy`  
> 文档版本：v1.0 · 2026-12-09  
> 文档用途：作为 Codex 开发独立 C++ 部署仓库的总体规格、接口契约和验收依据。  
> 当前状态：用户已完成 LeggedManip_Lab 训练与原 Python MuJoCo Sim2Sim 部署；新框架尚未实现或实机验证。  
> 约定：**必须**表示验收要求；**建议**表示可在记录理由后调整的设计；**待确认**表示必须依据用户本地模型、硬件、固件或实际测试决定，不能自行填入假数据。

## 0. 给 Codex 的执行约定

将本文视为需求与架构基线，而不是已经存在的代码。先检查当前工作目录、已有源码、训练任务、导出模型、依赖环境及参考仓库，再分阶段实施。若当前目录是训练仓库，不得未经用户同意覆盖其训练或部署代码；优先建立独立部署项目。已有用户修改不得丢弃。

- 首先创建项目骨架、六个脚本入口、CMake 模式隔离、接口定义和测试；然后完成仿真通信与策略迁移，最后开发实机功能。
- 每阶段先列出实际要改的文件与最小验证方式，然后实现、编译、运行测试，记录真实结果。不要以未编译的示例冒充可运行代码。
- 不要为了实现接口而伪造训练参数、关节映射、机器人反馈、CAN 协议、SDK 函数或硬件测试结果。缺少模型时可以使用明确标记的测试 fixture，但不可作为真实策略启动机器人。
- 参考仓库必须记录实际使用的 commit/tag、许可证以及复制或修改的文件；不默认跟踪任意最新分支。不需要引入整个训练工程作为运行依赖。
- 在实机硬件、固件、控制权限或安全参数未确认时，只允许实现并验证只读功能或模拟测试，不允许自动使能、发送关节指令或宣称 Sim2Real 完成。
- 每阶段更新 `docs/progress.md`：完成项、变更文件、测试命令与结果、已知问题、未解决依赖及下一阶段。实际验证优先于目录数量。

## 1. 项目背景与目标

### 1.1 背景

训练参考项目为 [LeggedManip_Lab](https://github.com/zzzJie-Robot/LeggedManip_Lab)。原 Go2 + PiPER 部署采用 Python 脚本，直接读取 MuJoCo 状态、构造历史观测、调用 TorchScript 策略并计算 PD 力矩。用户已验证训练和仿真部署成功，希望采用类似 Unitree / DeepRobotics 的独立 C++ 部署方式。

目标是迁移策略执行方式，而非重新设计 RL 算法。上层控制器应独立于 MuJoCo、PiPER CAN 驱动和 ROS 2，仿真与真机共用同一套控制源码、模型契约、FSM、动作处理与安全管理。

### 1.2 已确定的设计决策

| 项目 | 决策 |
|---|---|
| 核心开发语言 | C++17，CMake |
| 策略推理 | ONNX Runtime，初版 CPU 推理 |
| 机器人 | Go2 12 个腿部关节 + PiPER 6 个机械臂关节，初版不将夹爪并入策略维度 |
| 控制策略 | 单一全身联合策略；不拆为腿部与机械臂两个网络 |
| 通信 | Unitree SDK2 / Cyclone DDS；PiPER 硬件驱动实现 CAN ↔ DDS |
| 仿真 | 独立 C++ MuJoCo 进程，采用 Unitree 式 DDS 桥接（方案 A） |
| 真机 | Go2 官方 DDS 消息 + 独立 PiPER 硬件驱动 |
| ROS 2 | 可选上层接口、标准消息转换、任务指令和观测调试，不是核心控制依赖 |
| 工程入口 | 六个脚本，全部位于 `scripts/`；安装、编译、运行彼此独立 |
| 模式隔离 | 仿真与真机依赖、CMake 目标、构建目录、启动配置、DDS Domain 分离 |
| 初版平台建议 | Ubuntu 22.04 / x86_64 仿真；Linux x86_64 或 aarch64 真机；ROS 2 Humble 可选 |

操作系统、板载计算机型号、Go2 版本、PiPER 版本、固件、实际任务与 checkpoint 尚未确认，不能把上表平台建议视为用户已提供的信息。

### 1.3 非目标

初版不实现训练、Isaac Lab 集成、在线学习、多机器人编队、完整 MoveIt 2 / Nav2 / VLA 集成、GPU 强制推理、自定义硬件固件。夹爪控制、里程计、外部感知和复杂任务规划留作后续扩展。第一版不要为通用性引入不必要的插件体系、复杂消息总线或多个并行控制器。

## 2. 参考项目与复用边界

| 参考 | 重点参考内容 |
|---|---|
| [LeggedManip_Lab](https://github.com/zzzJie-Robot/LeggedManip_Lab) | 策略、观测顺序、控制参数、MJCF、原仿真基线 |
| [Unitree RL Lab](https://github.com/unitreerobotics/unitree_rl_lab) | `deploy/`、Go2 C++ 控制、FSM、ONNX、配置管理 |
| [Unitree MuJoCo](https://github.com/unitreerobotics/unitree_mujoco) | C++ 仿真器、DDS Bridge、仿真实机切换、遥控器 |
| [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2) | Go2 LowState / LowCmd、ChannelFactory、低层控制权限与 CRC 实现 |
| [Unitree ROS2](https://github.com/unitreerobotics/unitree_ros2) | ROS 2 消息定义、Cyclone DDS 配置、直接访问 Go2 状态 |
| [Lite3 RL Deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy) | 独立部署工程、控制状态机、仿真实机分离 |
| [PiPER SDK](https://github.com/agilexrobotics/piper_sdk) | 官方机械臂协议、反馈单位、命令、硬件与固件要求 |
| [ONNX Runtime C++ API](https://onnxruntime.ai/docs/get-started/with-cpp.html) | 模型加载、张量、Session、CPU 推理 |
| [ROS 2 Humble 文档](https://docs.ros.org/en/humble/) | ROS 接口、QoS、坐标系、工具 |

策略迁移关键源文件（公开版本，仅供对照）：

- [go2_piper.py](https://github.com/zzzJie-Robot/LeggedManip_Lab/blob/master/mujoco/deploy/deploy_mujoco/go2_piper/go2_piper.py)
- [config.yaml](https://github.com/zzzJie-Robot/LeggedManip_Lab/blob/master/mujoco/deploy/deploy_mujoco/go2_piper/config.yaml)
- [Go2 C++ deploy](https://github.com/unitreerobotics/unitree_rl_lab/tree/main/deploy/robots/go2)
- [Unitree MuJoCo README](https://github.com/unitreerobotics/unitree_mujoco#usage)

**复用原则：**优先使用官方 SDK 和消息定义，不重新实现 Go2 协议；MuJoCo 桥优先基于官方 C++ 实现扩展，而不是另建 UDP 控制链；PiPER SDK 的实际语言与支持模式以固定版本为准，不假设官方存在可直接链接的 C++ SDK。本文示例来自公开代码核对，但尚未读取用户本地 checkpoint 或运行任何机器人测试。

## 3. 总体架构

```mermaid
flowchart TB
    U[ROS 2 上层应用 / RViz / Teleop / 任务规划]
    B[可选 ROS 2 Bridge]
    C[rl_controller · C++17]
    U <-->|标准 ROS 2 消息| B
    B <-->|任务指令 / 状态 / 调试 DDS| C
    subgraph CORE[公共控制器]
      C --- F[FSM / Command Manager]
      F --- O[Observation Builder / History]
      O --- P[ONNX Policy Runner]
      P --- A[Action Processor / Safety]
    end
    C <-->|Go2 官方 LowState / LowCmd| D[Go2 DDS 接口]
    C <-->|ArmState / ArmCommand| E[PiPER DDS 接口]
    D <--> S[仿真：MuJoCo Simulator]
    E <--> S
    D <--> G[真机：Go2]
    E <--> H[真机：PiPER Driver]
    H <-->|SocketCAN / 官方协议| R[PiPER 实物]
```

图中仿真和真机后端是二选一，不得让同一控制器同时向两者发送命令。ROS 2 Bridge 还可以直接订阅底层反馈以提供只读标准状态。

### 3.1 模块职责

| 模块/进程 | 职责 | 不应承担 |
|---|---|---|
| `rl_controller` | 状态融合、FSM、用户任务、观测、推理、动作映射、安全与发布 | 物理仿真、直接 CAN 读写、ROS executor |
| `robot_interfaces` | Go2 官方 DDS、PiPER 自定义 DDS、内部状态结构、时间戳、消息适配 | 策略推理、SDK 之外的硬件动作逻辑 |
| `mujoco_simulator` | 加载 MJCF、物理步进、模拟关节 PD、发布状态、订阅目标 | ONNX 推理、RL 状态机、直接驱动实物 |
| `piper_hardware_driver` | CAN 通信、单位与方向转换、能力检测、设备级限幅及 watchdog | 策略推理、读取 MuJoCo |
| `go2_piper_bridge` | DDS 与 ROS 标准消息转换、只读调试和上层任务入口 | 直接发布 LowCmd / ArmCommand、绕过 FSM |

### 3.2 运行拓扑

仿真：`rl_controller` ↔ DDS Domain 1 ↔ `mujoco_simulator`；MuJoCo 内分别实现 Go2 和 PiPER 的 DDS 端点。真机：`rl_controller` ↔ DDS Domain 0 ↔ Go2 固件与 `piper_hardware_driver`。ROS 2 Bridge 可在相同 DDS 网络的本机或外部工作站运行。无 ROS 2 时控制器仍可通过本地交互设备/测试命令正常工作。

DDS 并非硬实时保障；线程周期、消息到达时间、状态新鲜度、设备 watchdog 均必须独立验证。

## 4. 目标工程目录

以下为目标布局，按开发阶段逐步创建，禁止为了目录完整而生成无功能的空壳模块。

```text
Go2_PiPER_rl_deploy/
├── README.md
├── LICENSE                         # 根据原创及引用代码许可证确定
├── THIRD_PARTY_NOTICES.md
├── .gitignore
├── CMakeLists.txt
├── CMakePresets.json
├── cmake/
│   ├── Dependencies.cmake
│   ├── FindONNXRuntime.cmake
│   └── Dependencies.lock           # 固定版本、架构、来源、校验值
├── scripts/
│   ├── install_sim.sh
│   ├── install_real.sh
│   ├── build_sim.sh
│   ├── build_real.sh
│   ├── run_sim.sh
│   ├── run_real.sh
│   └── lib/
│       └── common.sh               # 公共函数库，不是独立安装入口
├── config/
│   ├── simulation.yaml
│   ├── hardware.yaml               # 默认未配置/禁止使能
│   ├── fsm.yaml
│   ├── joint_map.yaml
│   ├── safety_sim.yaml
│   ├── safety_real.yaml
│   └── dds/
│       ├── simulation.xml          # 或按固定 SDK 配置方式生成
│       └── hardware.xml.in
├── policies/
│   └── go2_piper/
│       ├── policy.onnx             # 用户实际导出，缺失时明确报错
│       ├── deploy.yaml             # 唯一策略参数来源
│       └── manifest.yaml           # 来源、任务、checkpoint、hash
├── interfaces/
│   ├── CMakeLists.txt
│   ├── include/go2_piper/
│   │   ├── types.hpp
│   │   ├── robot_interface.hpp
│   │   ├── go2_dds_interface.hpp
│   │   └── piper_dds_interface.hpp
│   ├── src/
│   └── dds/idl/
│       ├── ArmState.idl
│       ├── ArmCommand.idl
│       ├── TaskCommand.idl
│       ├── RLStatus.idl
│       └── RLDebug.idl
├── controller/
│   ├── CMakeLists.txt
│   ├── include/go2_piper/
│   └── src/
│       ├── main.cpp
│       ├── controller.cpp
│       ├── policy_runner.cpp
│       ├── observation_builder.cpp
│       ├── action_processor.cpp
│       ├── command_manager.cpp
│       ├── fsm/
│       └── safety/
├── simulator/
│   ├── CMakeLists.txt
│   ├── include/
│   ├── src/
│   │   ├── main.cpp
│   │   ├── mujoco_simulator.cpp
│   │   ├── go2_dds_bridge.cpp
│   │   └── piper_dds_bridge.cpp
│   └── models/go2_piper/           # 完整 MJCF 及相对路径资源
├── hardware/
│   └── piper_driver/
│       ├── CMakeLists.txt
│       ├── include/
│       └── src/
│           ├── main.cpp
│           ├── piper_driver.cpp
│           └── piper_can.cpp
├── ros2_ws/src/                    # 可选，单独 colcon build
│   ├── go2_piper_msgs/
│   ├── go2_piper_bridge/
│   ├── go2_piper_description/
│   └── go2_piper_bringup/
├── tools/                          # 离线开发工具，可使用 Python
│   ├── verify_policy.py
│   ├── export_reference_trace.py
│   └── compare_traces.py
├── tests/
│   ├── unit/
│   ├── integration/
│   └── fixtures/
├── docs/
│   ├── architecture.md             # 可由本文复制作为初始规格
│   ├── deployment.md
│   ├── interface_contract.md
│   ├── safety.md
│   └── progress.md
├── third_party/                    # 按需引用，勿提交大体积安装产物
├── .deps/                          # 本地安装前缀，gitignore
├── build/                          # sim / real 分离，gitignore
└── logs/                           # 运行日志，gitignore
```

所有 `*.sh` 位于 `scripts/`（包含内部函数库），不在根目录增加重复的安装/编译/运行入口。`tools/` 中的 Python 文件仅用于离线验证，不是运行脚本。可以将接口头文件进一步细分，但避免一开始过度拆分。

## 5. 安装、编译、运行脚本规范

### 5.1 用户入口与职责

| 脚本 | 责任 | 禁止事项 |
|---|---|---|
| `scripts/install_sim.sh` | 安装公共依赖 + MuJoCo/可选图形依赖 | 安装 CAN 真机驱动、编译应用、启动进程 |
| `scripts/install_real.sh` | 安装公共依赖 + PiPER 所需硬件依赖 | 安装 MuJoCo/GLFW、编译应用、使能电机 |
| `scripts/build_sim.sh` | CMake 配置及编译公共目标 + 仿真器 | 隐式安装依赖、启动机器人 |
| `scripts/build_real.sh` | CMake 配置及编译公共目标 + PiPER Driver | 查找/编译/链接 MuJoCo |
| `scripts/run_sim.sh` | 检查配置，启动仿真器、等待反馈、启动控制器；可选 ROS Bridge | 自动编译/下载依赖、连接实机 |
| `scripts/run_real.sh` | 检查网卡/CAN/模型、启动只读驱动与控制器；可选 ROS Bridge | 默认使能硬件、安装/编译依赖 |
| `scripts/lib/common.sh` | 公共函数：路径、架构、版本检测、幂等安装、构建及进程清理 | 作为另一个用户安装入口或执行顶层副作用 |

**不再保留** `install_common.sh`、`install_unitree_sdk2.sh`、`install_onnxruntime.sh`、`install_mujoco.sh`、`install_piper.sh` 等独立安装脚本。公共安装逻辑只实现一次，特定模式的安装由对应入口负责。`common.sh` 应在被 source 时只定义函数和必要常量，不自动安装任何内容。

### 5.2 依赖矩阵

| 依赖 | 仿真 | 真机 | 说明 |
|---|:---:|:---:|---|
| C++ 工具链、CMake、Git、构建工具 | ✓ | ✓ | 依据系统支持的版本 |
| Eigen3、yaml-cpp、线程库 | ✓ | ✓ | 公共 |
| ONNX Runtime | ✓ | ✓ | CPU，选择 x86_64/aarch64 对应发行包 |
| Unitree SDK2、兼容的 Cyclone DDS/生成工具 | ✓ | ✓ | 版本和 ABI 一致；避免重复装同一库 |
| MuJoCo | ✓ | — | 仅 `simulator` |
| GLFW/OpenGL | 可选 | — | 仅 GUI 仿真；headless 可不装 |
| SocketCAN、CAN 工具/所需 SDK | — | ✓ | SocketCAN 为 Linux 内核接口；按实际驱动安装用户态工具 |
| ROS 2、colcon、ROS 消息包 | 可选 | 可选 | 用户显式 `--with-ros2`；也可在外部电脑安装 |
| PyTorch、Isaac Lab、CUDA | — | — | 不属于部署运行依赖 |

若最终选用 Python 版 PiPER SDK 作为过渡驱动，其 Python 环境只能属于真机专用可选依赖，不能引入训练依赖。目标仍以 C++ 为主；必须记录过渡选择和更换计划。

### 5.3 安装实现规则

- `set -euo pipefail`，绝对仓库路径由 `BASH_SOURCE` 推导，允许从其他工作目录调用；支持 `--help`，未知参数报错。
- `install_sim.sh` 和 `install_real.sh` source 同一份 `lib/common.sh`，调用同一公共安装函数，例如 `install_common_deps`。函数名是项目内部设计，不是系统命令。
- `uname -m` 识别 `x86_64` / `aarch64`；根据 `/etc/os-release` 验证平台；不支持的平台给出明确错误，不下载错误架构的库。
- 固定 SDK、DDS、ONNX Runtime、MuJoCo 版本与来源，记录在 `cmake/Dependencies.lock`；下载校验 hash，使用 `.deps/` 独立前缀，必要的 apt 安装只在安装阶段发生。
- SDK2 自带或依赖的 Cyclone DDS 与生成工具应形成一套兼容依赖；禁止重复安装不同版本后靠全局 `LD_LIBRARY_PATH` 碰运气。
- 检测已安装版本与校验信息，重复运行应尽可能跳过已满足依赖。允许显式修复/升级选项，但不默认升级系统，不改 `.bashrc`、不永久修改全局网卡配置。
- 安装依赖本身所需的编译（如固定版本 SDK 构建）允许在 install 阶段发生；**项目应用本体只由 build 脚本编译**。
- ROS 2 支持默认关闭；`--with-ros2` 可选择额外依赖并在 build 阶段构建 ROS 工作空间。不重复安装公共依赖。

伪代码（说明结构，Codex 必须实现实际函数）：

```bash
# install_sim.sh
source "${SCRIPT_DIR}/lib/common.sh"
parse_install_options "$@"
check_platform
install_common_deps
install_sim_deps
# 如果显式选择 --with-ros2，则 install_ros2_deps
```

```bash
# install_real.sh
source "${SCRIPT_DIR}/lib/common.sh"
parse_install_options "$@"
check_platform
install_common_deps
install_real_deps
# 如果显式选择 --with-ros2，则 install_ros2_deps
```

### 5.4 CMake 编译隔离

公共目标：`robot_interfaces`、`rl_core`、`rl_controller`、公共测试。仿真目标：`mujoco_simulator`；真机目标：`piper_hardware_driver`。建议额外选项 `BUILD_SIM_VIEWER` 与 `BUILD_TESTING`。顶层不得无条件 `find_package(mujoco)`、`find_package(glfw3)`、查找 PiPER SDK 或 `ament_cmake`。

示意顶层代码（实际依赖发现和 target 名称由实现验证）：

```cmake
cmake_minimum_required(VERSION 3.16)
project(Go2_PiPER_RL_Deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_SIM "Build MuJoCo simulator" OFF)
option(BUILD_REAL "Build hardware driver" OFF)
option(BUILD_SIM_VIEWER "Build simulator viewer" ON)

if(BUILD_SIM AND BUILD_REAL)
  message(FATAL_ERROR "Use separate sim and real build directories")
endif()

include(cmake/Dependencies.cmake)
add_subdirectory(interfaces)
add_subdirectory(controller)
if(BUILD_SIM)
  add_subdirectory(simulator)
endif()
if(BUILD_REAL)
  add_subdirectory(hardware/piper_driver)
endif()
include(CTest)
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
```

两种后端均关闭可用于仅编译公共库和测试。使用 `CMakePresets.json` 定义 `sim`、`real`，脚本调用相应 preset，避免同一组 CMake 参数重复维护；若选用 presets，需要在依赖检测中将 CMake 最低版本提高至实际使用的 preset schema 所要求的版本（例如 3.21），不得只依据上面的 3.16 示例。CMake 安装前缀/依赖路径由统一逻辑生成。

```bash
# 仿真：等价于脚本所调用的配置和构建
cmake -S . -B build/sim -DBUILD_SIM=ON -DBUILD_REAL=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/sim --parallel

# 真机
cmake -S . -B build/real -DBUILD_SIM=OFF -DBUILD_REAL=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/real --parallel
```

两目录不得复用 CMake cache。`build_sim.sh --headless` 关闭 viewer 目标；`build_{sim,real}.sh --with-ros2` 在公共接口构建完成后，使用独立的 ROS 2 build/install/log 路径进行 colcon 编译。Core build 不调用 colcon，不 source ROS 环境；ROS 编译环境不能污染 SDK2 的 CMake 查找路径。若用户未安装依赖，build 应报错并提示运行相应 install 脚本，而不是自动安装。

### 5.5 启动接口与用户操作

```bash
# 仿真工作站
./scripts/install_sim.sh
./scripts/build_sim.sh
./scripts/run_sim.sh

# 真机平台：默认只读，不会使能
./scripts/install_real.sh
./scripts/build_real.sh
./scripts/run_real.sh --config config/hardware.local.yaml
```

上述命令是未来开发完成后的 CLI 契约，不是本文交付的现有脚本。建议统一支持 `--config`、`--help`；仿真另支持 `--headless`，两种运行模式均可支持 `--with-ros2`。真机必须显式指定本地配置，默认只读（可提供 `--read-only` 作为显式选项），禁止通过启动参数直接进入 RL 状态。启用底层控制须经过后述人工授权与 FSM 检查。

`run_sim.sh` 启动 MuJoCo，等待真实的 Go2 和 PiPER DDS 反馈或健康检查通过（有超时），再启动控制器；不使用固定 sleep 冒充 ready。`run_real.sh` 检查网络与 CAN 配置，启动 PiPER 只读驱动、等待两侧反馈，再启动只读控制器。可选 Bridge 最后启动，不应成为核心 ready 的前置条件。

两脚本均负责子进程 PID、退出码、日志路径和 SIGINT/SIGTERM 清理；任一必要后端失败时不继续主动控制。真机退出先执行经验证的设备安全停机和控制权交接，再终止驱动，禁止仅依赖 kill 作为急停。运行脚本不自动 sudo、不配置 CAN 波特率、不修改网络、不启用机器人电机；必要系统配置在用户文档中明确说明。

### 5.6 依赖隔离验收

- 仿真在没有 CAN 硬件、PiPER 驱动和 ROS 2 的环境下可构建及运行。
- 真机版本在没有 MuJoCo、GLFW/OpenGL 开发包的干净环境下可构建；即使仓库仍包含 `simulator/` 源码，也不参与编译。
- `ldd` 和 ELF `NEEDED` 检查真机程序不链接 MuJoCo/GLFW，核心控制器不链接 ROS 2 或 CAN 驱动库；检查 CMake cache 和安装日志，避免隐式下载。
- 安装入口重复运行不重装已满足的依赖；修改代码后重新 build 不触发 apt 或下载；run 不触发编译或安装。
- README 只向普通用户展示上述两组三步命令，其他高级选项单独说明。

## 6. DDS 通信协议

### 6.1 DDS 与 ROS 2 的边界

Go2 通过 Unitree SDK2 所使用的 DDS 实现通信。ROS 2 可通过 Cyclone DDS RMW 使用相同底层标准，但能否直接订阅取决于 Domain、网卡、发现、话题名称映射、消息类型、序列化及 QoS。官方 Go2 消息已经有 Unitree ROS 2 适配；自定义 PiPER 消息不可仅靠 `rt/` 前缀就宣称 ROS 2 兼容。

```text
仿真默认：Domain 1 / lo（仅本机）
真机默认：Domain 0 / 显式指定连接 Go2 的网卡
ROS 2：ROS_DOMAIN_ID 必须匹配其要观察的网络
```

该选择与 Unitree MuJoCo 官方文档的配置相符。Domain 只是逻辑隔离，不是安全认证。默认仿真只绑定回环网卡；如远程观察仿真，需显式配置可达的隔离网段。真机必须核对真实网卡、路由及发布者来源，禁止自动猜测并连接实机。

### 6.2 Topic 契约（DDS wire 层）

| DDS Topic | 数据类型来源 | 发布者 | 订阅者 |
|---|---|---|---|
| `rt/lowstate` | Unitree 官方 `LowState_` | Go2 固件 / MuJoCo | controller、可选 Bridge、兼容 ROS 2 工具 |
| `rt/lowcmd` | Unitree 官方 `LowCmd_` | controller（唯一授权写者） | Go2 固件 / MuJoCo |
| `go2_piper/raw/arm_state` | 项目 `ArmState` | PiPER Driver / MuJoCo | controller、Bridge |
| `go2_piper/raw/arm_command` | 项目 `ArmCommand` | controller（唯一授权写者） | PiPER Driver / MuJoCo |
| `go2_piper/raw/task_command` | 项目 `TaskCommand` | 经授权的上层 Bridge | controller |
| `go2_piper/raw/rl_status` | 项目 `RLStatus` | controller | Bridge、监控工具 |
| `go2_piper/raw/rl_debug` | 项目 `RLDebug` | controller 非控制线程 | Bridge、日志工具 |

设计细化：之前讨论曾提出 `rt/piper/arm_state` 等名字。本文选择将自定义内部 DDS 话题放在 `go2_piper/raw/`，由可选 Bridge 显式转换为 `/piper/arm_state` 等 ROS 2 话题。这样可避免 raw IDL 与 ROS 类型未验证时的同名冲突及重复发布。Go2 官方的 `rt/lowstate`、`rt/lowcmd` 保持原样，不替换其消息类型。后续若要让自定义 IDL 直接互操作，必须进行专门的 ROS 类型生成与跨端测试，不能在两个方案中同时发布同名话题。

### 6.3 自定义消息字段（逻辑 schema，IDL 实现以生成工具为准）

统一采用固定长度数组表示 6 个机械臂关节。`protocol_version`、`sequence`、`source_id`/`session_id` 用于检测兼容性与重复/过期数据，不是鉴权。时间字段必须明确时钟来源；本地接收端另记 steady clock 接收时间。

| 消息 | 必需字段 |
|---|---|
| ArmState | protocol_version, source_id, sequence, sample_time_ns, clock_type, q[6], dq[6], tau[6], q_valid/dq_valid/tau_valid, connected, enabled, fault_code, control_mode, capabilities |
| ArmCommand | protocol_version, session_id, sequence, command_time_ns, requested_mode, q_des[6], dq_des[6], kp[6], kd[6], tau_ff[6], enable_request, valid_for_ms |
| TaskCommand | protocol_version, source_id, sequence, velocity[3], ee_pose[7], velocity_valid, ee_pose_valid, frame_id/frame_mode, valid_for_ms |
| RLStatus | sequence, fsm_state, robot_ready, control_authorized, policy_loaded, leg/arm_state_age, fault_code, missed_deadlines, inference_duration_us, control_period_us |
| RLDebug | sequence, policy_tick, observation（有界长度）, action_raw[18], action_clipped[18], target_q[18], actual_q[18], saturation_flags, sample_time_ns |

注：`tau` 不可测时设置 valid=false，不伪造为真实零力矩；调试消息应标记时间来源。自定义 IDL 命名空间建议 `go2_piper::dds`，实际使用 `idlc` 或兼容的 C++ 生成方式生成类型，禁止手写序列化结构来冒充 DDS 类型支持。固定版本 SDK2 如无法直接发布自定义生成类型，可使用同一兼容 DDS 运行库的原生 API（Cyclone DDS C API/C++ binding），无需改变架构。验证 SDK2 与自定义类型所在进程不会加载冲突 DDS 库。

### 6.4 QoS 与数据新鲜度

- Go2 官方话题：保持官方 QoS 与消息格式；以固定 SDK/固件的实际 QoS 和订阅测试为准。
- 高频状态/调试：建议 volatile、keep-last 小深度，状态优先最新值，调试允许丢失；是否 best effort 通过互操作测试确定。
- 自定义高频控制：建议 volatile、keep-last 1，禁止持久化重放旧控制命令；可靠性根据延迟和匹配测试确定，不能因 reliable 就省略 watchdog。
- 任务/模式请求：应具备明确的有效期限、序号、控制来源仲裁及必要的确认机制；禁止旧请求在重连后自动生效。
- 不以发送方 monotonic 时间与另一主机 monotonic 时间直接相减。用本地 steady clock 记录接收时间用于超时；跨主机同步需明确 NTP/PTP 等同步条件，估计误差并区分仿真时间。
- 控制器检查腿/臂反馈是否新鲜且时间差可接受；任一设备状态失效，禁止生成下一条主动控制命令并触发安全状态。具体阈值来自设备实测、控制周期与风险评估，真机配置未确认时不可使能。
- arm driver 独立检查控制 session、序号、命令超时、有效位、状态和限制；不能假设上游永远正常。发现多个命令写者时报警并进入安全状态；实机网络及物理控制权另行保证。

## 7. 公共数据类型与关节映射

### 7.1 内部类型

建议内部统一使用 SI（rad、rad/s、N·m、m、m/s），四元数使用 `(w,x,y,z)`；ROS 消息在边界转换至 `(x,y,z,w)`。明确内部 canonical joint order，所有数组的顺序写在类型定义与接口文档中。示例：

```cpp
constexpr std::size_t kLegDof = 12;
constexpr std::size_t kArmDof = 6;
constexpr std::size_t kDof = kLegDof + kArmDof;
using JointVector = std::array<float, kDof>;

struct RobotState {
    JointVector q{}, dq{}, tau{};
    std::array<float, 4> quat_wxyz{1, 0, 0, 0};
    std::array<float, 3> gyro_body{};
    std::uint64_t leg_rx_time_ns{}, arm_rx_time_ns{};
    bool leg_valid{false}, arm_valid{false}, imu_valid{false};
    // 实现中补充源时间、各字段有效位、序号、错误与能力。
};
struct RobotCommand {
    JointVector q_des{}, dq_des{}, kp{}, kd{}, tau_ff{};
    // 实现中补充命令有效性、模式、session 和序号。
};
struct UserCommand {
    std::array<float, 3> velocity{};
    std::array<float, 7> ee_pose{};  // xyz + wxyz；需有效 frame 与初始化
    bool velocity_valid{false}, ee_pose_valid{false};
};
```

默认零数组不是机器人有效姿态；不能将未初始化四元数/末端目标用于控制。接口至少提供 Init、ReadState（取得一致快照）、SendCommand、连接/健康状态及 RequestSafeStop。只读模式应明确阻止 SendCommand。底层回调只写入受保护的快照，不在回调中推理或操作 FSM。

### 7.2 关节顺序

原公开 Python 参考采用以下腿部重排（该置换恰好是自身的逆）：

```text
p = [3,4,5, 0,1,2, 9,10,11, 6,7,8]
```

按原脚本注释，策略腿部顺序为 FL、FR、RL、RR；MuJoCo 参考配置为 FR、FL、RR、RL；每条腿包含 hip、thigh、calf；PiPER 六关节按 joint1…joint6 保持顺序。**这是公开参考脚本约定，不代表用户所有训练版本或实物零位。**

实现时以原参考配置的 MuJoCo 顺序作为初始 canonical 顺序，明确 `policy_to_canonical` / `canonical_to_policy` 的映射方向；`joint_map.yaml` 通过关节名称定义训练顺序、canonical 顺序、MJCF joint/actuator、Go2 motor ID、PiPER joint ID、方向与零位。不要依赖 qpos/qvel 全数组切片，也不要把 motor ID 当作 MuJoCo joint ID。

- 使用关节名建立双射并检查缺失、重复、数组长度及范围；从映射生成逆映射。
- MuJoCo 用 `jnt_qposadr`、`jnt_dofadr` 与 actuator 映射获取真实索引；核对 transmission/gear、限位与传感器方向。
- 硬件的方向/零位转换在接口边界处理。参考模型默认角、action scale、kp/kd 有明确顺序，不得重复重排或重复缩放。
- Go2 与 PiPER 分包发送前保持同一策略 tick 的完整 18 维目标；分包时间差记录到诊断。
- 单元测试：唯一编号向量进行正向/逆向、单关节激励、角度正负号、默认姿态和每组动作的映射验证。真机验证先读后动。

## 8. 策略移植与参数契约

### 8.1 模型资产

将用户训练产生的 ONNX 模型复制到 `policies/go2_piper/policy.onnx`，如只有 `.pt`，优先复用训练仓库的导出流程，不自行猜测网络结构或归一化方法。保留 TorchScript 作为离线对照资产，可存于用户本地而非部署发行包。

`manifest.yaml` 记录训练仓库 commit、训练任务名称（Flat/WBC 等实际任务）、checkpoint 标识及 hash、ONNX hash、模型输入/输出名、dtype、shape、是否包含 observation normalizer、导出版本。检查是否为单输入单输出前馈模型；如果实际模型是 recurrent 或多输入，先更新契约再开发，禁止强行 reshape。

### 8.2 公开参考配置（不是实机安全配置）

下表根据 §2 所列公开 `go2_piper.py` 与 `config.yaml` 核对。实际部署一律以用户当前运行成功的 Python 配置、训练参数和导出模型为准。若不一致，必须记录差异并使用实际契约。

| 参数 | 参考值 |
|---|---|
| MuJoCo 仿真步长 | 0.005 s |
| Control decimation | 4 |
| 策略周期 | 0.02 s（50 Hz 仿真时间） |
| 仿真 PD 周期 | 0.005 s（200 Hz 仿真时间） |
| 动作维度 | 18 |
| 历史帧数 | 3 |
| 输入维度 | 210（70 × 3） |
| observation clip | ±100 |
| action clip | ±20 |
| action scale | 18 个 0.25 |
| 角速度 scale | 0.2 |
| 关节速度 scale | 0.05 |
| q_default、kp、kd | 读取实际参考配置；数组顺序必须明确 |

`deploy.yaml` 为策略参数唯一来源；不要在 `simulation.yaml`、`hardware.yaml`、C++ 常量中重复配置 action scale 或历史帧数。仿真参数与安全参数允许单独配置但不得静默覆盖训练契约。以下为基于公开参考值的 schema 示例，数组/帧等缺失项需实际导入，未完整时禁止加载生产模型：

```yaml
schema_version: 1
robot: go2_piper
policy:
  model: policy.onnx
  num_observations: 210
  num_actions: 18
  history_length: 3
  dt: 0.02
  observation_clip: 100.0
  action_clip: 20.0
observation:
  base_ang_vel_scale: 0.2
  joint_vel_scale: 0.05
  history_order: term_major_oldest_first
  quaternion_order: wxyz
  # 明确 velocity 与 ee_pose 的训练坐标系、尺度和初始命令
control:
  action_type: joint_position_offset
  # default_joint_pos、action_scale、kp、kd 均为 18 维
  # 必须从原模型配套 config.yaml 导入，canonical 顺序
```

配置加载时校验 schema_version、文件存在、模型维度、数组长度、映射双射、数值有限、正周期以及限制合理性。所有必须字段缺失时明确报错，不能使用隐式默认值补足实机参数。配置路径统一相对配置文件或显式仓库根解析，不依赖当前工作目录。

### 8.3 ObservationBuilder

参考脚本为 term-major（先类别、后该类别的历史），而不是 frame-major（先时间、后单帧全部类别）。单帧共有 70 维，三帧为 210 维：

| 观测类别 | 单帧维度 | 含历史维度 | 输入索引（0-based，闭区间） | 处理 |
|---|---:|---:|---|---|
| Base angular velocity | 3 | 9 | 0–8 | body gyro × 0.2 |
| Projected gravity | 3 | 9 | 9–17 | 由 wxyz 姿态构造机身坐标系重力 |
| Joint position | 18 | 54 | 18–71 | q - q_default，转为 policy 顺序 |
| Joint velocity | 18 | 54 | 72–125 | dq × 0.05，转为 policy 顺序 |
| Previous action | 18 | 54 | 126–179 | 上一周期裁剪后的网络动作，policy 顺序 |
| Velocity command | 3 | 9 | 180–188 | vx、vy、yaw_rate，按训练语义 |
| End-effector pose command | 7 | 21 | 189–209 | xyz + qw,qx,qy,qz，按训练语义 |

每类维护固定长度 ring buffer，历史从旧到新，初始零填充与公开脚本一致。只有在策略 tick 才推进历史，不按 DDS 收包频率或 200 Hz PD 周期推进。最终按表顺序拼接并执行 observation clip。验证所有数值有限后再调用模型。若训练时实际历史初始化不同，以实际任务为准。

重力投影应保持参考脚本的数学语义。若四元数表示 body-to-world 旋转，计算 `R(q)^T * [0,0,-1]`，并与原 Python 函数逐项比较。检查四元数合法性、传感器坐标轴与角速度表达坐标系；单位姿态应产生 `[0,0,-1]`。不能将世界坐标下的角速度直接当作 body gyro。

末端指令必须确认训练任务采用 body、world、arm base 或 mixed frame，明确位置与姿态各自使用的参考系；ROS 2 Bridge 只在已知语义和可用 TF 时进行变换。训练输入顺序为 wxyz，而 ROS `geometry_msgs/Quaternion` 为 xyzw 字段布局。不能简单按内存复制。零速度与末端初始姿态均需按照成功仿真进行初始化。

### 8.4 PolicyRunner

- ONNX Runtime Session 在初始化时创建，只加载一次，退出时 RAII 释放；使用 CPU provider，实际模型 metadata 与配置匹配后才进入 ready。
- `Infer(observation)` 仅执行网络推理，返回 policy 顺序 raw action；与 DDS、FSM、仿真器无关。预分配输入输出及工作区，限制线程数，避免每 tick 反复建 Session、分配大块内存或阻塞日志。
- 检查返回状态、shape、dtype、NaN/Inf，失败立即标记故障；不能用随机动作或零动作掩盖推理失败。
- 输入名/输出名从模型 metadata 获取并验证，不硬编码 `obs` 或 `actions` 名称；动态 batch 只在确认支持后设置 batch=1。
- 使用同一批原 Python 真实观测比较 TorchScript 与 ONNX；如归一化已在模型中，不能额外重复归一化。

### 8.5 ActionProcessor

网络动作是关节位置偏移而不是直接力矩。公开参考的动作语义为：

```text
raw_policy_action = ONNX(observation)
clipped_policy_action = clip(raw_policy_action, -20, 20)
canonical_action = map_policy_to_canonical(clipped_policy_action)
q_des = default_joint_pos + action_scale * canonical_action
```

`default_joint_pos` 与 `action_scale` 处于 canonical 顺序；以逐元素乘法计算。保留 raw、clipped、映射后的目标以及安全滤波后的目标用于诊断。上一帧动作观测应使用策略顺序的 clipped action（不是 q_des，也不是经额外实机限幅后的 target），除非实际训练契约另有规定。安全滤波引发显著偏差时需要记录并评估，不能将这种偏差视为策略正常跟踪。

仿真器每个物理步按目标位置、目标速度、kp、kd、前馈计算相应执行器输入，核对 actuator gear 与物理力矩的对应关系：

```text
tau = kp * (q_des - q) + kd * (dq_des - dq) + tau_ff
```

初始参考通常为 `dq_des=0`、`tau_ff=0`。Go2 SDK2 下发对应 motor 命令，不能再次执行同一 PD；PiPER 驱动根据实际支持的模式选择可执行字段，不得将未支持的 MIT 参数默认为真实生效。仅位置模式与训练 PD 存在动态差异，需要先做单臂响应匹配并在仿真中反映差异。

### 8.6 一致性测试（必须先于闭环实机）

离线工具从用户已成功运行的 Python 脚本采集逐 tick 的 q/dq/quat/gyro、命令、历史输入、raw action、clipped action、target q，并保存初始历史和控制周期。避免用随机观测作为唯一测试依据。

1. 在同一观测上比较 TorchScript vs ONNX 的输出。
2. 对同一原始输入序列，比较 Python 与 C++ ObservationBuilder 的 210 维向量，包含 reset、历史滚动、关节映射、指令变化、非零姿态。
3. 比较 C++ ONNX 输出、动作裁剪、关节映射及最终 target_q。
4. 建议初始数值容差为 `atol=1e-5, rtol=1e-4`（float32）；若超过，报告最大误差、对应 tick/字段/索引，分析原因，不任意放宽容差。
5. 验证一致后才比较闭环运动；不同进程的时序与物理系统扰动会累积，闭环轨迹不能仅按逐元素相等作为验收。

公开 Python 脚本有启动约 3 秒后才开始策略推理的条件，且 pacing 使用倍数 sleep。迁移时不要复制其墙钟 timing 行为为正式实时调度；仿真基线对齐时记录这些差异，并使 FSM 进入时的历史 warm-up 与参考行为可以明确复现。

## 9. 控制器线程与时间设计

| 线程/循环 | 初始频率或触发 | 责任 |
|---|---|---|
| DDS 接收 | 消息到达 | 复制状态与接收时间、检查数据基本合法性 |
| Policy/FSM | 50 Hz（参考） | 取一致状态快照，推进 FSM/历史，推理和动作处理 |
| Go2 输出 | 由 SDK/设备验证决定 | 发布最近有效的完整命令，超时独立检测 |
| PiPER 输出 | 由 CAN 总线与固件验证决定 | 发送 arm 命令，设备级校验与 watchdog |
| MuJoCo physics | 200 Hz 仿真时间（参考） | PD 与物理步进，状态反馈 |
| Viewer | 独立/降频 | 仅渲染，不阻塞仿真线程 |
| Debug / logger | 低频或异步 | 记录控制时序与观测，不阻塞策略 |

50 Hz 对应 20 ms，200 Hz 对应 5 ms。Go2 500 Hz、PiPER 100–200 Hz 只能作为早期评估目标，不是厂商保证；实际发送频率、反馈带宽与 watchdog 需固定硬件版本实测后配置。不要将策略频率误当成设备命令刷新频率。

实机周期使用 `std::chrono::steady_clock` + 绝对 deadline 调度，记录 deadline miss、推理耗时、输入数据年龄；迟到时不通过连续补发多个历史命令追赶。共享快照使用明确的 mutex/双缓冲/队列语义，验证无数据竞争；不要让 DDS 回调和 logger 阻塞控制循环。每个策略 tick 产生同一版本的 18 关节目标，高频发送线程读取最新有效目标，目标过期时不可无限重发。

仿真需支持两种时间策略：

- 正常 DDS 异步实时运行：MuJoCo 以模拟时钟 5 ms 步进，控制器以 20 ms 周期处理最新状态，记录 sim time、wall time、sequence 和实际 real-time factor。
- 用于回归的确定性模式：仿真在每 4 个物理步边界生成状态，等待匹配 tick 的控制目标（带超时），收到后再继续推进。使用仿真专用同步机制，不改变实机周期；暂停、重置时明确丢弃旧 command/session。

避免 viewer pause 或低实时率造成控制器历史在静止状态上反复推进。仿真暂停与恢复需同步 reset/hold，不能自动沿用旧目标。如果暂时未实现确定性 DDS 同步，至少提供离线 trace replay 作为数值回归，并明确异步仿真的限制。

## 10. FSM：有限状态机

FSM（Finite State Machine）管理机器人当前执行哪种控制模式及何时允许切换。每个状态建议提供 `Enter()`、`Run()`、`Exit()`；所有主动控制通过 FSM 与 SafetyManager 审核。FSM 是部署控制逻辑，不属于 RL 网络。

```mermaid
stateDiagram-v2
    [*] --> Passive
    Passive --> StandUp: 人工授权 + 状态有效 + 安全条件满足
    StandUp --> ArmReady: 站立稳定 + 碰撞检查通过
    ArmReady --> RLControl: 机械臂准备完成 + 显式 RL 请求
    RLControl --> Hold: 停止任务 / 受控退出
    Hold --> RLControl: 重新确认进入条件
    Hold --> LieDown: 经验证的复位请求
    LieDown --> Passive: 完成安全复位
    Passive --> Fault: 故障
    StandUp --> Fault: 故障
    ArmReady --> Fault: 故障
    RLControl --> Fault: 故障
    Hold --> Fault: 故障
    LieDown --> Fault: 故障
    Fault --> Passive: 排故 + 人工确认
```

| 状态 | 工作内容 | 转换前置条件 |
|---|---|---|
| Passive | 默认只读、检查模型及状态 | 不发送主动命令，人工授权后才进入下一阶段 |
| StandUp | 从实际反馈平滑过渡至经验证站姿 | 状态、权限、限位、支撑及机械臂姿态安全 |
| ArmReady | 机械臂过渡至经验证准备姿态 | 机械臂能力、零位、工作空间与碰撞检查通过 |
| RLControl | 构造观测、推理、处理动作、周期更新 | 策略、历史、任务指令、双侧反馈及安全检查通过 |
| Hold | 受控暂停任务/交接控制 | 必须定义实际设备能安全维持的状态，不等于永远保持上一命令 |
| LieDown | 安全收臂与机身复位 | 实物安装构型、碰撞和支撑顺序已验证 |
| Fault | 阻断 RL 输出、执行经验证的设备安全处置 | 禁止自动恢复；人工排故并复核后回 Passive |

上述 StandUp → ArmReady 顺序是初版设计，并非对所有 PiPER 安装构型安全。实际可要求机械臂先处于收拢姿态、外部支撑或调整顺序。不能直接复用纯 Go2 的站立参数。状态转换条件优先基于反馈而非固定时间。

进入 RL 时初始化 last_action、历史 buffer 与当前任务目标；warm-up 期间不产生未经验证的主动动作，必要时采用与原仿真一致的历史预热与目标平滑过渡。任何限位、异常姿态、反馈丢失、超时、NaN、设备错误、急停均可触发 Fault。Fault 如何维持支撑、减速、阻尼、停机或撤销使能需依据设备能力和实际风险评估；禁止笼统地设置全部电机为零力矩或无条件断电（可能导致跌落）。

## 11. MuJoCo 仿真模块

### 11.1 实现范围

参考 `unitree_mujoco` 的 C++ simulator 与 SDK2 bridge，导入用户已验证的 Go2 + PiPER MJCF 和 mesh（包含完整相对路径、关节、执行器、传感器与场景资源）。模型文件不属于真机运行依赖。

- Go2 DDS bridge：发布与官方一致的 `LowState_`，接收 `LowCmd_`；核对各个 motor ID、IMU、CRC/相关约束。未模拟传感器不得伪造为真实数据；记录支持话题范围。
- PiPER DDS bridge：同一 `mjData` 中的六个关节，发布自定义 `ArmState`，订阅 `ArmCommand`；仿真和真机 driver 使用相同 IDL/schema。
- 物理线程统一拥有 MuJoCo model/data，通信回调仅更新目标快照，避免多线程同时修改 `mjData`。
- 对两个分包使用明确的有效性及超时处理，读取 actuator 对应关节状态并执行 PD；每次 `mj_step` 由仿真器独占调用。
- 支持 GUI 和 headless；headless 不依赖显示器与 GLFW，便于 CI 测试；提供模型加载诊断、关节/传感器列表及暂停/重置处理。
- 仿真运行时不加载 ONNX、不会连接 SocketCAN，不使用实机网卡，不启动 PiPER 实机 driver。

### 11.2 仿真验收

先在无策略模式验证 DDS 反馈和关节映射；使用仿真专用的有限测试指令检查单关节方向、速度和 PD 响应；再运行离线策略一致性、站立/收臂/全身闭环、速度与末端命令跟踪、异常通信测试。使用相同 MJCF、策略、初始姿态、命令序列及仿真步长对比原 Python 基线，记录误差、频率与延迟，不只用肉眼判断。

## 12. 真机模块

### 12.1 Go2

使用官方 SDK2 与 Go2 对应的 unitree_go 消息定义；核对固件和机型是否支持用户所需的低层控制权限。不要假设所有 Go2 版本都支持相同权限。SDK2 与 ROS 2 不得同时作为低层命令写者。

- 第一阶段只订阅 LowState，校验 motor q/dq、IMU、状态频率、时间戳及映射。
- 低层控制权限申请/释放、运动服务互斥、LowCmd 的有效字段、mode、CRC、发布频率等，严格复用并核对固定版本 SDK2 的官方 Go2 low-level 示例。
- 不在启动脚本中自动关闭运动服务或夺取控制权。人工授权与设备安全前置条件满足后，才执行官方支持的控制权交接。
- Go2 硬件配置必须明确网卡、机型、允许控制的设备、限制、状态超时、急停与复位流程；示例配置默认禁止使能。

### 12.2 PiPER

目标为独立 `piper_hardware_driver`，可用经过验证的 C++ CAN 实现与官方协议；如必须先复用官方 Python SDK，只能作为真机专用的独立过渡进程，保持 DDS 契约不变，且核心 C++ 不依赖 Python。

- 核对实际 PiPER 版本/固件、CAN 适配器、接口名称、波特率、CAN ID、反馈和命令协议、使能/停机方式。禁止猜测 CAN 帧或盲目发送。
- 某些官方 SDK 接口的关节角为 0.001°，如果当前接口确实采用该单位，则 `rad = raw * π / 180000`。速度和力矩需分别依据对应字段说明转换，不能直接套用角度公式。
- 读取六关节真实状态，转换成 canonical SI 单位，发布能力、错误、使能和有效位。实机 driver 只读启动，未授权不发送运动或使能命令。
- 关节位置控制与 MIT 控制能力必须以实际硬件支持为准。如果仅支持位置控制，反馈能力需明确标记；收到非支持模式应拒绝或进入显式配置的经过验证适配模式，而不是悄悄忽略 kp/kd/tau_ff。
- 驱动独立检查方向、零位、目标角度、速度、力矩限制、通信超时与硬件状态。CAN 超时、bus-off、设备故障和进程崩溃均需测试；不能依赖 RL Controller 仍在线才能处置。
- 不将 PiPER 命令塞进 Go2 LowCmd 的预留 motor 字段。夹爪如需控制，另定义独立接口并明确不改变当前 18 维策略输入输出。

### 12.3 真机验收顺序

只读采集 → 与独立官方工具对比 → 安全支撑下独立设备验证 → 只读 shadow inference（计算但不发送） → 完成风险评估与人工授权 → 经验证的低层联合控制 → 逐步全身策略测试。每阶段未通过不得进入下一阶段；初版文档不得直接提供跳过人工授权的启动入口。

## 13. ROS 2 集成方案

### 13.1 两种访问方式

**方式 1：直接查看 Go2 官方 DDS 话题。** 安装官方 [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) 消息与兼容的 Cyclone DDS RMW 后，ROS 2 工具可以直接订阅 `rt/lowstate` 对应的 `/lowstate`，不要求启动 RL Controller 或本项目 Bridge。需要在相同 DDS Domain、正确网卡、消息类型与 QoS 条件下才成立。

**方式 2：本项目的可选 ROS 2 Bridge。** 将项目 raw DDS 的 PiPER、RL 调试数据和任务命令映射为 ROS 2 自定义或标准消息；聚合 Go2 + PiPER 关节状态、生成标准话题。初版优先显式转换，而不是自行假设 ROS 2 IDL 互操作。Bridge 只发布上层任务，不能绕过控制器直接发低层命令。

### 13.2 ROS 2 Topic 规划

| ROS 2 Topic | 类型（规划） | 方向 / 说明 |
|---|---|---|
| `/lowstate` | `unitree_go/msg/LowState` | 由 Go2 原始 DDS 直接提供，Bridge 不重复发布 |
| `/lowcmd` | `unitree_go/msg/LowCmd` | 仅用于观察已有命令；严禁其他节点主动发送 |
| `/piper/arm_state` | `go2_piper_msgs/msg/ArmState` | raw DDS → ROS，只读 |
| `/joint_states` | `sensor_msgs/msg/JointState` | Go2 + PiPER 聚合，名称与 URDF 一致 |
| `/imu/data` | `sensor_msgs/msg/Imu` | 原始 IMU 转换，正确 frame 与时间戳 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → TaskCommand；速度指令及超时管理 |
| `/ee_pose_cmd` | `geometry_msgs/msg/PoseStamped` | ROS → TaskCommand；末端目标，校验 frame |
| `/ee_pose` | `geometry_msgs/msg/PoseStamped` | FK 与可用 TF 算得的实际末端位姿，注明来源 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 状态、超时、硬件故障与能力 |
| `/rl/status` | `go2_piper_msgs/msg/RLStatus` | FSM、是否授权、推理耗时、控制周期、健康状态 |
| `/rl/debug` | `go2_piper_msgs/msg/RLDebug` | 观测、动作、关节目标、误差、限幅标志 |
| `/tf`、`/tf_static` | TF2 | URDF / robot_state_publisher；禁止重复 TF 来源 |
| `/odom` | `nav_msgs/msg/Odometry` | 后续：有真实估计来源后再发布 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 可选仿真时间，不能在真机发布 |

可按需要从 `/rl/debug` 派生 `/rl/action`、`/rl/observation` 等便于绘图的话题，不必在第一版重复发布所有字段。若发布机械臂目标的诊断镜像，使用独立的只读调试 topic，避免提供直接写 `/piper/arm_command` 的 ROS 路径。ROS 2 JointState 的 effort 不可用时留空或采用合法的显式缺失表示，禁止虚构反馈。

### 13.3 Bridge 工程组织

- `go2_piper_msgs`：ROS 接口定义，与内部 DDS schema 明确字段映射，但不要求 wire 类型同名。
- `go2_piper_bridge`：DDS subscriber/publisher + rclcpp node，订阅 raw 状态、发布标准话题，接收任务命令并经过来源仲裁和坐标转换后发布 TaskCommand。部署前验证 SDK2 DDS 库与 ROS RMW ABI/版本相容；如无法稳定共存，拆成两个进程通过明确 IPC 传输，不强行在同一进程混用不同 DDS 库。
- `go2_piper_description`：与实际安装相符的 URDF/Xacro，joint/link 名称、base/arm mount TF、mesh；不能直接把 MJCF 当 URDF。
- `go2_piper_bringup`：ROS 2 launch、RViz 与诊断配置，按模式选择 Domain 与 use_sim_time；仅启动 Bridge/ROS 工具，不创建另一套 RL 控制器。

Bridge 可以只读运行；任务转发需显式允许并通过 controller 的 CommandManager。若收到 `/cmd_vel` 或 `/ee_pose_cmd` 更新，保持另一分量的有效状态及独立超时，不因一条消息到达就刷新另一分量的有效期。手柄/键盘、ROS 任务源应有明确优先级和接管机制。上层请求不等于实机使能。

### 13.4 仿真与真机 ROS 2 操作（未来接口验收示例）

依据 Unitree ROS 2 官方说明安装 `unitree_go` 等消息、选择对应 ROS 2 发行版和 DDS 版本。以下使用 Humble 作为建议环境，官方 setup 文件路径须按实际 clone 与安装位置调整。先 source 正确的 ROS 工作空间，再核对最终环境变量与 DDS 网卡。

```bash
# 仿真监控终端
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/setup_local.sh
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=1
ros2 topic list
ros2 topic echo /lowstate
ros2 topic hz /lowstate
ros2 topic info /lowstate -v
```

```bash
# 真机监控终端：先配置官方 setup.sh 中的正确网卡
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/setup.sh
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
ros2 topic list
ros2 topic echo /lowstate
```

Bridge 启动并 source 本项目 ROS overlay 后，可进一步执行：

```bash
ros2 topic echo /piper/arm_state
ros2 topic echo /joint_states
ros2 topic hz /joint_states
ros2 topic echo /rl/status
ros2 topic info /rl/debug -v
```

没有消息时检查：Domain、`CYCLONEDDS_URI`、网卡、多播/网络可达性、ROS daemon 是否使用旧环境、消息包 overlay、DDS 类型、QoS 及发布者实际存在。纯 DDS 控制器可能不表现为 ROS Node，因此 `ros2 node list` 不显示并不代表无法通信。

仿真使用 `/clock` 时，ROS Bridge 与上层工具的 `use_sim_time` 需一致，硬件 watchdog 始终使用本地 monotonic clock；不能用会暂停的 ROS 仿真时间做实机安全超时。远程调试需配置可达网卡；不要为了方便将仿真 Domain 设为真实机器人 Domain。

### 13.5 调试与数据采集

RViz 使用 URDF + robot_state_publisher + `/joint_states` + TF；PlotJuggler 观察目标/实际关节、跟踪误差、末端轨迹和推理周期；rosbag 记录实验数据。示例只记录状态及诊断，不向实机回放命令：

```bash
ros2 bag record /joint_states /imu/data /piper/arm_state /rl/status /rl/debug /ee_pose
```

任何含控制指令的 bag 只能在与实机隔离的离线或仿真网络回放。ROS 2、RViz、rosbag 退出或卡顿时，核心控制器仍应在原周期运行或按已定义安全策略处理任务超时。

## 14. 安全与故障处置

仿真通过并不证明真机安全。`SafetyManager`、设备级 watchdog 和物理急停分别独立设计。不能以软件 Domain 隔离、ROS 2 停止发布或杀死进程替代物理急停。

| 检查 | 要求 |
|---|---|
| 配置与模型 | hash、维度、关节映射、版本、真机限制完整；缺失即禁止使能 |
| 状态有效 | 腿部、机械臂与 IMU 新鲜度，NaN/Inf，四元数，设备状态与错误 |
| 动作约束 | 独立的关节物理位置/速度/力矩限制、目标变化率；action clip 不能替代物理限位 |
| 自碰撞与机身稳定 | 安装构型、末端工作空间、机身姿态、支撑和载荷；不具备已验证保护则限制实验范围 |
| 控制权限 | 单一主动命令源，人工授权，原运动服务不与 RL 抢占控制 |
| 命令超时 | controller 与 driver 均检测；过期、断链、重连后的旧指令不可继续生效 |
| 推理异常 | 停止采用异常动作，执行经验证的受控处置，不静默吞错 |
| 急停与故障 | 独立物理急停/设备保护；Fault 锁存、人工复核，不自动重启 RL |
| 日志 | 记录触发原因、状态、命令、时间及限幅事件，不能阻塞控制循环 |

实际角度、增益、力矩、速度、姿态与超时阈值由用户硬件规格及实测确定。真机配置不得直接复制仿真 `kp/kd` 或 `action_scale × clip` 当作安全参数；后者可产生很大的位置偏移。未确认安全处置方法时保持只读，不将 `Fault` 的抽象接口实现为空函数。

## 15. 开发里程碑与交付验收

Codex 应按阶段交付可验证的最小功能。可根据实际依赖调整顺序，但不得绕过实机安全门槛。

| 阶段 | 实施内容 | 验收标准 |
|---|---|---|
| M0：环境和资产调查 | 固定参考 commit、识别用户任务与 checkpoint、核对 MJCF、硬件未知项 | `docs/progress.md` 有真实来源和未确认列表；不猜配置 |
| M1：工程基础 | 六个脚本、共享函数、依赖锁、CMake、公共数据类型、测试 | sim/real 独立配置和构建；公共依赖只实现一次；脚本无副作用越界 |
| M2：DDS 接口 | 官方 Go2 类型、PiPER/Task/Status/Debug IDL、状态快照、QoS | 两进程发布订阅测试、单位/序号/超时测试；无 ROS 依赖 |
| M3：独立 MuJoCo | 18 关节模型、Go2 与 PiPER DDS bridge、GUI/headless | 正确发布状态、仿真单关节与 PD 响应、断链处置；无策略亦能运行 |
| M4：策略迁移 | ONNX、参数解析、ObservationBuilder、ActionProcessor | 同一输入 trace 与原 Python 一致；错误模型/非有限数据被拒绝 |
| M5：控制器与 FSM | 周期线程、CommandManager、状态切换、SafetyManager | 仿真中 FSM 路径、warm-up/reset、异常与超时测试；无自动进入 RL |
| M6：Sim2Sim 端到端 | 运行脚本、闭环速度和末端跟踪、统计频率与误差 | 三步命令可启动；与原仿真基线对比并记录可复现实验；未达标则继续排查 |
| M7：ROS 2 可选接入 | Unitree 直接监控、Bridge、标准话题、URDF/RViz | 仿真实测 topic list/echo/hz；关闭 ROS 后核心仍正常；无重复写者 |
| M8：真机只读与驱动 | SDK2 权限接口、PiPER CAN 协议、只读启动、设备级安全 | 无 MuJoCo 环境构建；硬件状态与官方工具一致；只读不发送主动命令 |
| M9：Sim2Real 实验 | 独立设备与 shadow inference、人工审核、联合控制 | 所有前置测试与安全流程通过，由用户现场执行、记录实测数据；不能由 Codex 自动宣称完成 |

每阶段结束时提供构建命令、测试命令、结果及已知问题。若没有用户模型或实物，M4 可先做明确标记的 fixture 测试，M8/M9 的实际硬件验收保持待办。建议第一轮 Codex 任务限定 M0–M2，而不是一次生成整套未经验证的实机程序。

## 16. 测试方案与 Definition of Done

### 16.1 自动化测试清单

- `test_config`：缺失字段、错误模型路径、非有限数值、非法维度、未知 schema。
- `test_joint_mapping`：正逆映射、命名、方向与零位、每个单关节。
- `test_observation`：历史 reset、term-major、裁剪、重力投影、上一帧动作、frame/单位。
- `test_policy_runner`：模型 metadata、模型输出、异常推理、Python trace 一致性。
- `test_action_processor`：动作裁剪、映射、逐元素 scale、q_default 和限幅，不重复缩放。
- `test_fsm`：不授权不使能、正常转换、所有状态 Fault、恢复条件与控制交接。
- `test_dds_roundtrip`：官方/自定义消息、QoS 匹配、断链、序号、过期、重连、版本不匹配。
- `test_safety`：无效反馈、迟到、姿态/限位、NaN、重复命令、目标超时，使用 mock，不连接机器人。
- `test_sim_headless`：模型加载、18 关节反馈、PD、tick、暂停/恢复、通信异常。
- `test_ros2_bridge`：raw → ROS 字段/时间/单位、TaskCommand 方向、无反馈环、无主动低层写者。
- `test_dependency_isolation`：在最小容器或独立构建环境分别构建 sim/real；脚本 shellcheck（如果可用）；验证 real 不链接仿真库。

```bash
# 未来实现后的常规测试命令
ctest --test-dir build/sim --output-on-failure
ctest --test-dir build/real --output-on-failure
```

CI 默认仅执行离线与仿真测试，禁止自动连接物理机器人、启动实机控制或要求 CAN 设备在线。硬件测试使用独立人工流程并保存设备版本及实际结果。性能验收记录 p50/p95/p99/max 推理和控制周期、deadline miss、状态年龄、分包延迟、内存使用；以目标 20 ms 策略周期和实际设备风险确定通过阈值，不编造 benchmark。

### 16.2 初版完成条件

- README 仅需三步安装/编译/运行即可完成仿真部署；真机同样三步启动只读模式。
- `rl_controller` 在两个模式使用同一源码与同一经验证策略契约，不含 MuJoCo/ROS/CAN 强制依赖。
- 公共参数、脚本逻辑、DDS schema、关节映射有唯一维护源；sim/real 依赖和 build 分离。
- 原 Python 与新 C++ 数值一致性通过，仿真闭环实验结果可复现。
- 可选 ROS 2 Bridge 提供约定的标准和诊断话题；不启动 ROS 2 也可控制仿真。
- 真机只读和安全保护能力有真实测试记录；主动实机部署须另行通过人工验收，不能把“编译成功”等同于“实机成功”。
- 文档明确支持的系统架构、SDK/固件、操作步骤、配置字段、故障诊断、限制与后续事项。

## 17. 仍需用户本地确认的信息

| 信息 | 影响范围 | 未提供时的处理 |
|---|---|---|
| LeggedManip_Lab 本地 commit、训练任务、checkpoint、ONNX/TorchScript | 策略契约、数值对照 | 公开参考仅为基线，暂停真实策略验收 |
| 实际训练配置、原仿真 config 与 MJCF | 关节顺序、观测、增益、末端坐标 | 不猜参数；先完成框架或 fixture 测试 |
| 仿真/板载 OS、CPU 架构、编译器 | 依赖锁、安装脚本 | 先支持已验证平台，其余清晰报错 |
| Go2 具体机型、固件、低层权限、网卡 | SDK2、真实权限交接 | 只读 |
| PiPER 具体型号/固件、CAN 适配器、控制模式 | 真机 driver、响应模型 | mock/只读；不猜 CAN 报文 |
| 安装姿态、载荷、关节零位、方向、限位、急停 | 安全、状态机、URDF | 禁止使能 |
| ROS 2 发行版、是否安装于板载机 | 可选 Bridge | core 不依赖 ROS；Bridge 单独构建 |

## 18. 建议给 Codex 的首轮任务指令

将本文件放在新仓库 `docs/architecture.md`（或者仓库根目录），可按下述提示启动开发：

> 阅读 `docs/architecture.md`，将其作为 Go2 + PiPER RL 部署项目的规格。先检查当前工作目录和用户已有代码，保留用户修改。优先实施 M0–M2：核对参考仓库及本地训练资产，建立独立 C++17/CMake 工程、scripts 下六个用户入口与唯一公共函数库、sim/real 构建隔离、DDS 公共消息与接口、最小自动化测试。不要修改训练算法，不要安装不属于当前模式的依赖，不要编造 SDK/CAN API 或实际策略参数。将依赖固定并记录来源和版本；先验证可编译性及 DDS round-trip。每阶段记录文件变更、命令、真实测试结果与未确认事项。没有实机授权时不得发送电机命令。M0–M2 通过后，按 M3–M9 逐步推进，不一次性生成未验证的全量代码。

后续可分别指定“按文档完成 M3”，“按文档完成 M4 的 trace 对齐”等任务。若设计发生调整，更新本规格、接口契约、测试和变更记录，避免代码与文档失同步。

---

**核心约束总结：**一套 C++ RL 控制器、一套策略契约、一套公共 DDS 接口，两种独立后端，六个统一脚本入口，可选 ROS 2 上层。以数值对齐保证策略迁移，以依赖隔离保证真机部署精简，以人工授权、FSM、设备级 watchdog 和实际测试保证实机使用边界。
