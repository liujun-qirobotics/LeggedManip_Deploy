# LeggedManip 部署项目：Isaac Sim 迁移中

当前阶段保留 Go2 + PiPER 的 WBC C++ 策略核心、ONNX 策略、通用 Xbox 手柄输入以及与仿真器无关的状态和动作处理。项目正转向 ROS 2 + Isaac Sim 5.1；ROS 2 接口、WBC 节点及 Isaac Sim 仿真适配已实现；技能层与真机控制尚未实现。

## 安装与构建公共核心

在 Ubuntu 22.04 使用系统 C++ 工具链，不要求部署核心使用 Conda。准备 CMake、C++ 编译器、`libyaml-cpp-dev`、`libssl-dev`、`curl` 后：

```bash
./scripts/install_core_deps.sh   # 下载并校验官方 ONNX Runtime C++ 发布包
./scripts/build_core.sh
ctest --test-dir build/core --output-on-failure
./build/core/controller/policy_probe policies/go2_piper/policy.onnx
```

ONNX Runtime 下载包和安装目录在 `third_party/`，核心编译产物在 `build/core/`。也可通过 CMake 变量 `ONNXRUNTIME_ROOT` 指向已准备的官方 C++ 发布包。`env -u LD_LIBRARY_PATH` 可以避免当前 shell 中其他库覆盖项目依赖。

## 项目内容

- `controller/`：WBC 策略、模式切换与平滑过渡的公共核心；已提供 ROS 2 节点并接入 Isaac Sim。旧 `sim_fsm.hpp` 仅作迁移参考，实际新接口见 `wbc_controller.hpp`。
- `interfaces/include/`：与通信后端解耦的状态、命令和关节名称类型，不是已完成的 ROS 2 消息接口。
- `simulator/`：Isaac Sim 适配和场景配置，启动说明见 [Isaac Sim 仿真部署](docs/isaac_sim.md)。
- `ros2_ws/src/`：ROS 2 消息、模式服务与 WBC 节点，详情见 [ROS 2 接口说明](docs/ros2_wbc.md)。
- `teleop/`、`config/teleop.yaml`：通用 Xbox 兼容手柄输入及映射；尚未连接 ROS 2 或仿真控制器。
- `policies/go2_piper/`：ONNX 策略、参数和来源清单。
- `tests/fixtures/`：旧策略数值回归参考轨迹，用来检查重构前后的推理一致性，不证明 Isaac Sim 闭环一致。

## 后续阶段

1. 完成手柄、夹爪和相机接入，继续调试 Isaac Sim 闭环和场景碰撞。
2. WBC 仿真闭环稳定后，增加 ROS 2 Action 和技能子行为树。

Isaac Sim 环境和训练仓库不由本阶段安装或修改。当前 `TaskCommand.idl` 及旧原生 DDS 接口已移除，ROS 2 消息类型已定义。

## Isaac Sim 场景预览

使用本机已有的 Isaac Sim 5.1 和 `env_leggedmanip`：

```bash
./scripts/preview_isaac_scene.sh
# 或指定其他 USD 场景（默认镜头仍指向 1205 场景出生点）
./scripts/preview_isaac_scene.sh /absolute/path/to/scene.usda
```

默认加载 `f1-1205_locomotion_scene/isaac/scene_with_visual.usda`；仅预览碰撞地面时可指定同目录的 `scene.usda`。脚本默认使用 `/home/ub/software/isaac-sim-5.1.0` 和 `/home/ub/miniconda3`，可分别通过 `ISAAC_SIM_ROOT`、`LEGGEDMANIP_CONDA_ROOT` 覆盖。楼体 NuRec 外观是否可见取决于 Isaac Sim 的渲染支持；该预览不加载机器人、不启动控制。场景提供方说明墙体没有碰撞、扫描空洞可能导致掉落。

## WBC 核心接入约定

`WbcController::Step` 由适配层以策略周期调用，输入关节、机体状态和目标，输出关节目标及 PD 参数。接口支持 Hold、向 WBC 过渡、WBC、减速、返回 Hold、Lie 及故障；Hold 稳定后方可进入 WBC。适配层负责关节名称映射、反馈超时检查、手柄任务坐标积分、夹爪和时钟，并在进入 WBC 后同步初始末端目标 `(0.450, 0, 0.578, 1, 0, 0, 0)`。失效反馈会令核心进入故障并停止输出有效命令；当前无故障复位接口。上述逻辑经过核心及 Isaac Sim 地面场景的基本闭环测试，参数仍需在更多运动和场景中调试。
