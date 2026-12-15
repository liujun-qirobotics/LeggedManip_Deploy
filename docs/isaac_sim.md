# Isaac Sim 仿真部署

当前运行链路：Isaac Lab（Python 3.11）通过 ROS 2 标准消息发布关节与 IMU；系统 ROS 2 Humble 适配节点按名称映射至 WBC 的 18 关节顺序。WBC 节点输出关节位置、速度、增益和力矩；Isaac 按每个 5 ms 物理步计算 PD 力矩。两个 ROS 进程和 Isaac 进程各自隔离 Python 环境。此处不使用项目自定义原生 DDS 接口。

## 依赖及启动

- 本机 Isaac Sim 5.1、Isaac Lab、`env_leggedmanip` 和训练仓库 `/home/ub/software/LeggedManip_Lab`；训练侧机器人 USD 及其引用依赖不会复制到本项目。
- 系统 ROS 2 Humble、本项目 ONNX Runtime 和 ROS 2 构建产物。
- 1205 场景资产放在项目根目录 `f1-1205_locomotion_scene/`。由于资产和压缩包较大，它们被 Git 忽略，克隆项目后需要自行准备。

```bash
./scripts/install_core_deps.sh    # 首次准备 ONNX Runtime
./scripts/build_ros2.sh
./scripts/run_isaac.sh           # 启动 GUI、ROS 2 适配器和 WBC
```

测试或服务器环境可用 `./scripts/run_isaac.sh --headless`；`--scene f1-1205_locomotion_scene/isaac/scene.usda` 只加载碰撞地面；默认加载 `scene_with_visual.usda`。关闭仿真或按 Ctrl+C 会停止本次启动的控制节点。`logs/isaac/wbc.log` 和 `adapter.log` 包含控制节点日志；主终端输出 Isaac 日志。

可以从另一个**系统 ROS 环境**终端请求模式：

```bash
source /opt/ros/humble/setup.bash
source build/ros2/install/setup.bash
ros2 topic echo /wbc/status
ros2 service call /wbc/set_mode legged_wbc_interfaces/srv/SetMode "{mode: 1}"  # WBC
ros2 service call /wbc/set_mode legged_wbc_interfaces/srv/SetMode "{mode: 2}"  # Hold
ros2 service call /wbc/set_mode legged_wbc_interfaces/srv/SetMode "{mode: 3}"  # Lie
```

进入 WBC 后使用 `/wbc/task_target` 发布目标；空闲时会以零速度保持初始末端目标。手柄 ROS 节点、夹爪控制、机器人相机、视角跟随和技能尚未接入。服务排队和实际切换结果的区别见 [ROS 2 接口](ros2_wbc.md)。

## 场景与控制参数

`simulator/config/isaac.yaml` 配置场景、训练仓库位置、出生点、地面参考高度、仿真周期和命令超时。场景路径相对于项目根目录；其他机器应调整训练仓库路径。当前出生点地面 z 为 -1.42953968 m，机器人基座初始高度取地面 +0.35 m。更换场景时应同时更新 `scene`、`spawn_xyz` 和 `ground_height`。

训练策略的末端 z 在训练场景地面为 0 的世界参考系中表示。ROS 上游给出的末端 z 是当前仿真世界高度：WBC 节点进入策略前减去 `ground_height`，状态报告时再加回。初始的训练参考值 0.578 m 因而对应当前场景的世界高度约 -0.852 m。这里假定训练平地基准为 z=0 且地面参考高度不随机器人位置变化；不平地面上的任务规划应明确使用实际世界坐标。

模型训练使用延迟 PD 执行器和不同参数；当前部署按 WBC 命令的增益和力矩直接计算，不模拟训练时随机执行器延迟。位置和角速度使用 Isaac 模型的根姿态和机体坐标角速度，四元数发送为 ROS xyzw 后在适配节点转为策略 wxyz。关节顺序按名称检查，缺失或重复将拒绝；适配节点转换为 FR、FL、RR、RL、机械臂 1～6 的顺序。

节点使用墙上时钟定速，Isaac 物理步长 5 ms，状态和策略周期 20 ms；实时性能不足时仿真可能慢于墙上时间并触发超时，目前不支持暂停、加速或仿真时钟同步。接收到 WBC 命令后，如超过 `command_timeout` 未收到新命令，仿真将停止。启动时在首条命令到来前用站立 PD 维持姿态。

扫描场景仅提供地面碰撞；墙、天花板无碰撞，扫描空洞可能造成掉落。首次接入使用了 `scene.usda` 的地面版本进行物理闭环测试；楼体 NuRec 外观显示效果和感知数据仍需在 GUI 中检查。
