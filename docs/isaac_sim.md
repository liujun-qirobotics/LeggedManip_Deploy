# Isaac Sim 仿真部署

当前运行链路：Isaac Lab（Python 3.11）通过 ROS 2 标准消息发布关节与 IMU；系统 ROS 2 Humble 适配节点按名称映射至 WBC 的 18 关节顺序。WBC 节点输出关节位置、速度、增益和力矩；Isaac 按每个 5 ms 物理步计算 PD 力矩。两个 ROS 进程和 Isaac 进程各自隔离 Python 环境。此处不使用项目自定义原生 DDS 接口。

## 依赖及启动

- 本机 Isaac Sim 5.1、Isaac Lab 和 `env_leggedmanip`；机器人 USD 和关节配置位于 `simulator/scene/robot/go2_piper/`。
- 系统 ROS 2 Humble、本项目 ONNX Runtime 和 ROS 2 构建产物。
- 当前 `simulator/config/isaac.yaml` 使用 1205 建筑场景 `simulator/scene/f1-1205_locomotion_scene/isaac/scene_with_visual.usda`；该大型资产被 Git 忽略，克隆后需要自行准备。也可切换为项目内的 `simulator/scene/simple_course.usda`。

```bash
./scripts/install_dependencies.sh    # 首次准备 ONNX Runtime
./scripts/build.sh
./scripts/run_isaac.sh           # 启动 GUI、ROS 2 适配器和 WBC
```

测试或服务器环境可用 `./scripts/run_isaac.sh --headless`；`--scene simulator/scene/f1-1205_locomotion_scene/isaac/scene.usda` 只加载碰撞地面；可使用 `scene_with_visual.usda` 加载完整建筑。关闭仿真或按 Ctrl+C 会停止本次启动的控制节点。`log/runtime/isaac/wbc.log` 和 `adapter.log` 包含控制节点日志；主终端输出 Isaac 日志。

可以从另一个**系统 ROS 环境**终端请求模式：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /wbc/status
ros2 service call /wbc/set_mode legged_wbc_interfaces/srv/SetMode "{mode: 1}"  # WBC
ros2 service call /wbc/set_mode legged_wbc_interfaces/srv/SetMode "{mode: 2}"  # Hold
ros2 service call /wbc/set_mode legged_wbc_interfaces/srv/SetMode "{mode: 3}"  # Lie
```

进入 WBC 后由指令协调节点统一发布 `/wbc/task_target`；导航、技能和手柄应使用协调节点输入接口，详见 [指令协调节点说明](指令协调节点说明.md)。手柄 ROS 节点已接入，使用方式见 [手柄说明](teleop.md)。仿真启动时在训练 USD 上增加两个独立夹爪滑动关节；`/wbc/gripper_request` 接收 `std_msgs/msg/Int8`，`1` 打开、`-1` 关闭，`/wbc/gripper_state` 发布两个关节的 `sensor_msgs/msg/JointState`。开合参数在 `simulator/config/isaac.yaml` 的 `gripper` 中配置；物体抓取效果仍需验证。视角跟随与技能尚未接入。服务排队和实际切换结果的区别见 [ROS 2 接口](ros2_wbc.md)。

## 场景与控制参数

`simulator/config/isaac.yaml` 配置场景、机器人资源位置、出生点、地面参考高度、仿真周期和命令超时。场景路径相对于项目根目录。可选轻量场景 `simulator/scene/simple_course.usda` 包含地面、四面碰撞墙、斜坡、台阶、箱体，以及可受重力作用的苹果、香蕉和易拉罐简化模型。苹果和香蕉是程序化几何模型，并非真实扫描模型。

轻量场景与原 1205 建筑场景的出生点和地面高度对齐；在这两者之间只需修改 `scene`：

```yaml
scene: simulator/scene/simple_course.usda
# 或：scene: simulator/scene/f1-1205_locomotion_scene/isaac/scene_with_visual.usda
```

对其他任意 USD 场景，需要根据其实际出生点和地面高度调整 `spawn_xyz` 和 `ground_height`。当前两份场景出生点的地面 z 均为 -1.42953968 m，机器人基座初始高度取地面 +0.35 m。

机器人配置和 USD 及其引用资源已复制到 `simulator/scene/robot/go2_piper/`，`robot_root` 指向该目录；策略文件独立位于 `policies/`。

训练策略的末端 z 在训练场景地面为 0 的世界参考系中表示。ROS 上游给出的末端 z 是当前仿真世界高度：WBC 节点进入策略前减去 `ground_height`，状态报告时再加回。初始的训练参考值 0.578 m 因而对应当前场景的世界高度约 -0.852 m。这里假定训练平地基准为 z=0 且地面参考高度不随机器人位置变化；不平地面上的任务规划应明确使用实际世界坐标。

模型训练使用延迟 PD 执行器和不同参数；当前部署按 WBC 命令的增益和力矩直接计算，不模拟训练时随机执行器延迟。位置和角速度使用 Isaac 模型的根姿态和机体坐标角速度，四元数发送为 ROS xyzw 后在适配节点转为策略 wxyz。关节顺序按名称检查，缺失或重复将拒绝；适配节点转换为 FR、FL、RR、RL、机械臂 1～6 的顺序。

节点使用墙上时钟定速，Isaac 物理步长 5 ms，状态和策略周期 20 ms；实时性能不足时仿真可能慢于墙上时间并触发超时，目前不支持暂停、加速或仿真时钟同步。接收到 WBC 命令后，如超过 `command_timeout` 未收到新命令，仿真将停止。启动时在首条命令到来前用站立 PD 维持姿态。

可选的 1205 扫描场景仅提供地面碰撞；墙、天花板无碰撞，扫描空洞可能造成掉落。楼体 NuRec 外观显示效果和感知数据仍需在 GUI 中检查。

## 导航传感器

默认关闭。F1-1205 场景可开启 `navigation.enabled`，启动后执行 `./scripts/inspect_navigation.sh` 检查收包。依赖、坐标、RViz2 配置和限制详见 [雷达与 IMU 仿真对接方案](../雷达与IMU仿真对接方案.md)。

## 单机器人仿真性能配置

默认由 CPU 执行 PhysX 和关节张量计算，GPU 负责 GUI 渲染。启动后查看 `ISAAC_READY` 中的 `physics_device=cpu`。如需对比 GPU 物理后端，将 `simulator/config/isaac.yaml` 的 `physics_device` 改为 `cuda:0` 后重启。切换后端时应重新检查行走和夹爪表现。

Isaac 主循环依次计算控制力矩、推进物理、更新机器人状态，再按各自节拍发布状态和渲染。四足、机械臂和双指使用 `IdealPDActuator` 保留力矩限幅，内部增益置零，避免重复施加主循环已计算的 PD 力矩。该配置省去零延迟缓存。

关闭相机时，`rendering.gui_interval_steps` 默认每 10 个物理步刷新一次 GUI。增大该值会降低画面刷新率。可将 `rendering.profile` 从 `default` 改为 `performance` 减少部分特效。启用相机时采用性能配置和相机采样节拍。

终端每 250 个状态发布间隔输出一行 `ISAAC_STATE_TIMING`。其中 `mean_ms`、`p95_ms`、`max_ms` 分别为平均、95 分位和最大间隔，`over_100ms` 为超过 100 ms 的次数。统计使用单调时钟，仅覆盖仿真发布端。判断 WBC 是否超时还需查看 `log/runtime/isaac/wbc.log`。

## GUI 观察视角

在 `simulator/config/isaac.yaml` 的 `viewport.mode` 中选择启动视角。点击 Isaac Sim 视口使窗口获得键盘焦点后，使用以下按键。切换仅在本次运行中生效。

| 按键 | 模式 | 观察方式 |
|---|---|---|
| F1 | `free` | 停在当前视角，随后可用鼠标自由移动 |
| F2 | `follow` | 随机身平移，观察方向固定在世界坐标系，默认从世界 X 轴负方向观察 |
| F3 | `chase` | 默认模式，随机器人航向转动，忽略机身横滚和俯仰 |
| F4 | 重置 | 恢复启动配置并清除平滑历史。若配置为自由视角，则重新定位到机器人斜后上方 |

两种跟随模式共用水平距离、横向偏移、视点高度和目标高度。增大 `smoothing.height_tau` 可以减弱步态颠簸，减小 `yaw_tau` 可以更快跟上转向。时间常数为零即取消该方向的平滑。视角仅在有头显示时更新，不改变传感器安装位姿或话题。跟随视角没有墙体遮挡检测，室内可缩短 `distance` 或切换到自由视角。

## 头部和腕部相机

两台相机直接挂载在物理仿真正在使用的同一份 Isaac Stage、同一台机器人上。`simulator/config/isaac.yaml` 可设置开关、位置、姿态和帧率。当前配置目标为双相机各 30 FPS、640×480；启动 `./scripts/run_isaac.sh` 时若启用相机，会同时启动独立 ROS 2 节点 `isaac_camera_publisher`。相机捕获仍由 Isaac 进程完成，ROS 转发和图像发布由独立节点完成；不再创建第二份 Stage 或同步机器人副本。

- `/camera/head/rgb`、`/camera/head/depth`、`/camera/head/camera_info`
- `/camera/wrist/rgb`、`/camera/wrist/depth`、`/camera/wrist/camera_info`
- `/tf_static`：`base → head_camera_optical_frame`、`end_effector → wrist_camera_optical_frame`

深度编码为 `32FC1`，单位米。光学坐标系按 ROS 约定，+Z 是光轴；头部光轴向前且俯视约 15°，腕部光轴朝末端 +X。两组 TF 的平移与四元数直接取自 YAML 中相机相对挂载连杆的安装位姿。当前未发布 `base` 到 `end_effector` 的完整机器人 TF 链。相机是近似针孔模型，不是经过标定的 D435。渲染使用 performance 设置和 DLSS；ROS 输出为 640×480，内部渲染分辨率和画质可能不同。

两台相机通过 Isaac Lab 的 TiledCamera 批量渲染，YAML 中相机 prim 的末级名称必须相同且安装连杆须为同一父 prim 下的兄弟节点。相机按仿真时间使用 6、7 步交替的节拍采样，避免将 200 Hz 物理步固定除以 7 得到约 28.6 Hz；该采样目标并不保证墙钟时间内达到 30 FPS。图像在 GPU 读取后进入长度为 1 的异步发布缓冲，消费者跟不上时丢弃旧帧；独立相机 ROS 发布进程异常退出时，启动脚本会提示并继续运行物理和 WBC。启动时预热相机后才开始发布物理状态。`log/runtime/isaac/camera.log` 是 ROS 发布节点日志；主终端会输出 `CAMERA_CAPTURE`（帧率、渲染和读取耗时、丢帧）以及超过 50 ms 的 `CAMERA_SLOW_RENDER`。

目前 GPU 渲染调用仍由 Isaac 仿真主循环执行，ROS 节点分离不能保证渲染不会延迟物理更新。地面场景的短时并行接收帧率约 29 FPS；完整 NuRec 建筑场景仍出现超过 100 ms 的状态反馈间隔并使 WBC 进入 Fault，尚未达到 30 FPS 并行验收目标；不要通过重复旧状态或盲目放大 WBC 超时掩盖延迟。`--camera-preview` 用启动站立姿态观察相机并忽略 WBC 命令。机器人、场景和后续添加的垃圾处于同一 Stage，不再需要动态场景副本同步。NuRec 建筑的深度准确性仍需验证。
