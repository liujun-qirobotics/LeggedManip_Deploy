# LeggedManip_Deploy

面向 Unitree Go2 + PiPER 四足机械臂的 ROS 2 部署项目。在 MuJoCo 住宅场景中运行 ONNX 全身控制策略，支持手柄遥操、QiNav 导航、腕部 RGB-D 感知和自主抓放。

[快速开始](#快速开始) · [遥操指南](docs/02_遥操与视角.md) · [三目标工作流](docs/06_腕部视觉与三目标工作流.md) · [管控平台与 QiNav 接入](QiNav接入改动说明.md)

## 主要功能

- **全身控制**　协调底盘、机械臂和夹爪，支持站立、趴下、WBC 和手柄接管。
- **住宅仿真**　提供住宅场景、雷达、IMU 和腕部相机，可接入 QiNav 建图、定位和导航。
- **视觉抓放**　结合目标分割、深度图和 GG-CNN，通过 ROS 2 Action 执行对齐、抓取、放置和末端移动。

## 环境依赖

| 组件 | 要求 |
|---|---|
| 基础环境 | Ubuntu 22.04、ROS 2 Humble、colcon、CMake、C++17、curl |
| 仿真与控制 | MuJoCo 3.3.7 C SDK、libglfw3-dev、libegl-dev、libyaml-cpp-dev、ONNX Runtime |
| ROS 2 与技能 | livox_ros_driver2 消息包，系统 Python 安装 py_trees、NumPy、SciPy |
| 视觉推理 | Python 3.10、PyTorch、Ultralytics、OpenCV |
| 导航与任务编排 | 独立的 QiNav 工程及对应地图，手柄遥操可独立运行 |

## 快速开始

完成基础环境及 SDK 安装后，按实际路径设置环境变量。下方为默认值。

```bash
git clone https://github.com/liujun-qirobotics/LeggedManip_Deploy.git
cd LeggedManip_Deploy

export MUJOCO_ROOT="$HOME/sdk/mujoco-3.3.7"
export LIVOX_INSTALL="/opt/sdk_lidar/livox_ros_driver2/install"
export GGCNN_PYTHON="$HOME/miniconda3/envs/py310/bin/python"

./scripts/install_dependencies.sh  # 下载 ONNX Runtime C++ 依赖
./scripts/setup_ggcnn.sh           # 下载并校验视觉模型权重
./scripts/build.sh
./scripts/run_mujoco.sh
```

仿真使用系统 Python，视觉推理单独使用 `GGCNN_PYTHON`。默认启动住宅仿真、WBC、手柄、技能服务和腕部视觉，并接收 `/cmd_vel`。**QiNav 需单独启动**。手柄按 `LB + Y` 进入 WBC，按 `LB + A` 返回保持姿态，再按一次趴下。

| 启动命令 | 用途 |
|---|---|
| `./scripts/run_mujoco.sh --teleop-only` | 仅遥操，关闭导航输入、技能和视觉 |
| `./scripts/run_mujoco.sh --mapping` | 加载不含待抓物体的建图场景 |
| `./scripts/run_mujoco.sh --headless` | 无窗口运行 |

## 配置与文档

| 配置 | 用途 |
|---|---|
| [deploy.yaml](policies/go2_piper/deploy.yaml) | WBC 策略与控制参数 |
| [mujoco.yaml](simulator/config/mujoco.yaml) | 场景、仿真和传感器 |
| [skills.yaml](simulator/config/skills.yaml) | 视觉目标、对齐、抓取和放置参数 |
| [teleop.yaml](src/teleop/legged_teleop/config/teleop.yaml) | 手柄映射 |

首次使用可从 [项目目录与编译](docs/01_项目目录与编译.md) 和 [整体控制架构](docs/03_整体控制架构.md) 开始。自主任务依次参考 [住宅建图与保存](docs/04_住宅建图与保存.md)、[导航与抓放](docs/05_导航与抓放手动测试.md) 和 [腕部视觉与三目标工作流](docs/06_腕部视觉与三目标工作流.md)。

运行日志位于 `log/runtime/mujoco/`，最近的抓取识别结果保存在 `ggcnn_results/`。
