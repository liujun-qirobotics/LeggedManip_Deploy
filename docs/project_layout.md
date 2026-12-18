# LeggedManip_Deploy 目录说明

从仓库根目录运行 `./scripts/build.sh`。colcon 在 `src/` 递归发现下列 7 个包，分组目录不影响包名。

| 分组 | 功能包 | 主要内容 |
| --- | --- | --- |
| wbc | legged_wbc_core | ONNX 推理、控制状态机、关节顺序和 C++ 数据类型 |
| wbc | legged_wbc_controller | wbc_node、command_coordinator |
| wbc | legged_wbc_interfaces | WBC 消息与服务 |
| teleop | legged_teleop | gamepad_node、手柄映射库和 config/teleop.yaml |
| skills | legged_skill_manager | 技能执行与行为树 |
| skills | legged_skill_interfaces | ROS 2 Action 定义 |
| simulation | legged_isaac_bridge | isaac_adapter、雷达、IMU 与相机发布程序 |

## 运行资源

- `simulator/config/` 存放仿真与技能参数。场景路径从仓库根目录解析。
- `simulator/isaac/` 由 Isaac 环境运行。桥接包安装时会复制共享的 `navigation_stream.py`，修改该文件后请重新编译。
- `simulator/scene/` 存放机器人、简易场景与本机 F1-1205 建筑资产。建筑目录及 ZIP 不提交 Git，换机后在此处解压。
- `policies/go2_piper/` 存放策略和运行参数。导航地图保存在 `maps/2d/`。
- `third_party/installed/ort/` 提供 ONNX Runtime。安装脚本读取 `scripts/Dependencies.lock`。
- `scripts/` 提供编译、环境加载、启动与诊断命令。用法见 [手动测试指南](部署侧手动测试指南.md) 和 [导航启动指南](QiNav仿真导航启动指南.md)。

## 构建与排查

`build/` 为编译目录，`install/` 为安装目录。colcon 日志在 `log/`，运行日志在 `log/runtime/isaac/`。清理整个 log 目录会同时移除运行日志。

包内测试位于各包的 `test/`，独立场景检查位于 `simulator/test/`。以下命令在构建后执行，无需启动仿真。最后两项需要本机 QiNav、Livox 消息库及建筑资产。

```bash
ctest --test-dir build/legged_wbc_core --output-on-failure
ctest --test-dir build/legged_teleop --output-on-failure
./scripts/check_qinav.sh
./scripts/check_navigation.sh
```
