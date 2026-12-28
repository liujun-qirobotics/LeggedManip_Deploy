# LeggedManip_Deploy

Go2 + PiPER 的 ROS 2 Humble 工作空间。当前住宅场景使用 MuJoCo、ONNX 全身控制和 QiNav。

## MuJoCo 住宅仿真

```bash
./scripts/build.sh --mujoco
./scripts/run_mujoco.sh
```

默认住宅包含苹果、香蕉和易拉罐。重新建图追加 `--mapping`。默认接收导航速度并启动腕部视觉与技能服务，按第 06 篇另行启动 QiNav。

- [01 项目目录与编译](docs/01_项目目录与编译.md)
- [02 遥操与视角](docs/02_遥操与视角.md)
- [03 整体控制架构](docs/03_整体控制架构.md)
- [04 住宅建图与保存](docs/04_住宅建图与保存.md)
- [05 导航与抓放手动测试](docs/05_导航与抓放手动测试.md)
- [06 腕部视觉与三目标工作流](docs/06_腕部视觉与三目标工作流.md)

全量编译还需要 GLFW 开发包、MuJoCo C SDK 和 Livox ROS 2 消息包。默认从 `/opt/sdk_lidar/livox_ros_driver2/install` 加载消息包，可通过 `LIVOX_INSTALL` 指定路径。

## 全量编译与技能检查

在 Ubuntu 22.04 安装 ROS 2 Humble、colcon、CMake、C++ 工具链、`libyaml-cpp-dev` 和 `curl`。首次缺少 ONNX Runtime C++ 时执行 `./scripts/install_dependencies.sh`。该脚本仅安装项目内的 ONNX Runtime，ROS 2 需另行安装。

在仓库根目录运行以下命令。

```bash
./scripts/build.sh
./scripts/run_mujoco.sh
```

在另一个终端进入仓库根目录，加载环境后查看技能。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 action list -t
```

## 工作空间与测试

功能包位于 `src/`。构建脚本使用 `colcon build --base-paths src`，避免扫描第三方源码。构建产物、安装文件、colcon 日志分别位于 `build/`、`install/`、`log/`，运行日志位于 `log/runtime/mujoco/`。

控制器包的 C++ 测试可以在编译后独立运行，无需启动仿真。

```bash
ctest --test-dir build/legged_wbc_core --output-on-failure
ctest --test-dir build/legged_teleop --output-on-failure
```
