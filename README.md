# LeggedManip_Deploy

Go2 + PiPER 的 ROS 2 Humble 工作空间。支持 Isaac Sim 5.1 仿真、ONNX 全身控制、手柄操作及末端移动、抓取和放置 Action。

## 编译与启动

在 Ubuntu 22.04 安装 ROS 2 Humble、colcon、CMake、C++ 工具链、`libyaml-cpp-dev` 和 `curl`。首次缺少 ONNX Runtime C++ 时执行 `./scripts/install_dependencies.sh`。该脚本仅安装项目内的 ONNX Runtime，不安装 Isaac Sim 或 ROS 2。

在仓库根目录运行以下命令。

```bash
./scripts/build.sh
./scripts/run_isaac.sh
```

启动脚本自动加载工作空间，仿真使用已有的 `env_leggedmanip` 和 Isaac Sim。默认场景需要本地 `simulator/scene/f1-1205_locomotion_scene/` 资产。场景切换见 [Isaac Sim 仿真部署](docs/isaac_sim.md)。

在另一个终端进入仓库根目录，加载环境后查看技能。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 action list -t
```

切换 WBC、调用技能、查看结果及排查故障见 [部署侧手动测试指南](docs/部署侧手动测试指南.md)。

## 工作空间与测试

功能包位于 `src/`。构建脚本使用 `colcon build --base-paths src`，避免扫描第三方源码。构建产物、安装文件、colcon 日志分别位于 `build/`、`install/`、`log/`，运行日志位于 `log/runtime/isaac/`。

控制器包的 C++ 测试可以在编译后独立运行，无需启动仿真。

```bash
ctest --test-dir build/legged_wbc_core --output-on-failure
ctest --test-dir build/legged_teleop --output-on-failure
```

- [目录说明](docs/project_layout.md)
- [ROS 2 接口](docs/ros2_wbc.md)
- [指令协调节点](docs/指令协调节点说明.md)
- [手柄操作](docs/teleop.md)

- [QiNav 建图与重定位](docs/QiNav建图与重定位.md)
- [QiNav 仿真导航启动指南](docs/QiNav仿真导航启动指南.md)
- [QiNav 操作技能接入约定](docs/QiNav技能调用接口.md)
