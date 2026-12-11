# 仿真姿态与模式切换

仅适用于 MuJoCo 仿真，DDS 固定为本机回环、Domain 1；不是实机控制或实机安全方案。

## 初始站立

使用 `sim_state_publisher --initial-stand --accept-sim-commands` 时，通过关节名称初始化四足和机械臂：默认四条腿依次为 `[0, 0.67, -1.3]` rad，PiPER 6 关节均为 0，可由仿真 YAML 的 `stand_pose` 修改。默认腿部数值取固定 Unitree SDK2 2.0.2 的 `example/go2/go2_stand_example.cpp` 中 `_targetPos_2`，称为官方示例站立参考，不推断适用于所有实机。默认基座仿真初始高度 0.35 m 取自选定训练快照。状态发布在两侧初始仿真命令到达前暂停物理步进，避免 DDS 发现期间无控制下落。

仿真控制器初始为 Stand，使用宇树该示例的腿部 `kp=60, kd=5` 保持姿态；PiPER 目标为 0。不进行策略推理，直到接收显式 `rl` 请求。

## DDS 请求/响应

`sim_mode_client` 与 `sim_mode_controller` 通过项目仿真专用 DDS request/response 话题工作，不是 ROS 2 service；控制器也可以接入仿真手柄：

- `status`：查询当前状态和累计推理周期。
- `rl`：在站立满足反馈条件后请求 WBC；从上一周期关节目标用默认 2 秒平滑插值过渡到训练配置中的 canonical 默认关节角，随后进入 WBC，并在默认 2 秒内平滑混合策略目标和训练增益。
- `hold`：退出 WBC 时先保持策略运行，将速度指令按加速度限制渐变到零并等待至少 0.5 秒，再从上一周期目标和增益开始插值，返回示例站立目标和 PiPER 全零，达到反馈条件后保持 Stand。控制目标连续不代表已证明接触力或物理冲击为零。
- `lie`：从 WBC 或过渡阶段请求时先返回并确认站立与 PiPER 全零，再过渡到趴下参考；处于站立时需要先满足站立就绪。趴下腿部目标取同一官方示例的 `_targetPos_3`，机械臂目标为零。它是示例关节目标，不能视作已验证的实机趴下流程。
- `stand`：从 Lying 平滑返回站立。

响应的 `accepted` 只表示接收并允许请求，不代表动作完成；`state` 可用 status 查询。状态编号：1 Stand（终端显示 HOLD）、2 ToWbc、3 Wbc、4 ReturnStand、5 ToLie、6 Lying、7 Fault、8 Braking。仿真关节位置容差通常为 0.15 rad；检查站立目标时四足外展关节使用 0.22 rad，检查 WBC 准备目标时小腿关节使用 0.18 rad，以容纳本模型从趴下起立后的静态偏差。up_z≥0.90，机身角速度≤0.5 rad/s，连续满足 0.5 s 后才完成过渡，时限 10 s。这些值为仿真测试参数，不是硬件安全限制。PiPER 全零是目标，反馈有 PD 静态误差。请求无身份鉴权，仅依赖仿真网络隔离，不可在实机网络使用。

## 操作与验证

```bash
./scripts/build_sim.sh
./scripts/run_sim.sh
# 在另一终端，依次执行；根据 status 等待过渡完成
env -u LD_LIBRARY_PATH ./build/sim/controller/sim_mode_client status
env -u LD_LIBRARY_PATH ./build/sim/controller/sim_mode_client rl
env -u LD_LIBRARY_PATH ./build/sim/controller/sim_mode_client hold
env -u LD_LIBRARY_PATH ./build/sim/controller/sim_mode_client lie
```

可显式设置 `GO2_PIPER_TEST_SCENE` CMake cache 变量启用完整模型自动化测试；该测试验证启动前没有推理、WBC、Hold 返回、第二次 WBC、Lie 先返回再趴下。日志在 `logs/`。`--simulation-test` 是早期仅回环的直接策略调试入口，会绕过此模式流程，不是常规启动入口。

默认打开固定视角图形窗口，左键拖动旋转视角，右键拖动平移，中键拖动或滚轮缩放；按 Esc 或关闭窗口会结束仿真。窗口单独订阅仿真状态，不发送控制指令；画面超过 0.5 秒未更新时显示 STATE STALE。终端每 0.5 秒输出模式、机身世界坐标、姿态和速度/末端目标；完整控制器日志在 `logs/controller.log`。无图形环境可使用 `./scripts/run_sim.sh --headless`；纯无头安装及构建可分别使用 `./scripts/install_sim.sh --headless` 和 `./scripts/build_sim.sh --headless`。恢复图形构建时重新运行 `./scripts/install_sim.sh`（如尚未安装图形依赖）和 `./scripts/build_sim.sh`。

默认场景和机器人模型保存在 `simulator/robot/go2_piper/`，不依赖训练仓库路径。`scene_unitree.xml` 基于宇树官方 Go2 场景，将机器人 include 换成带独立手指的 `go2piper_task.xml`；机器人默认在世界原点附近，面向障碍物。官方原始 Go2 模型不含 PiPER，不能直接用于本策略。

## 场景与参数配置

`simulator/config/simulation.yaml` 是默认运行配置。`scene` 指向 MuJoCo 场景 XML；相对路径以 YAML 所在目录为基准，也支持绝对路径。替换时将新的场景及所需模型、网格、纹理放到 `simulator/robot/`，修改该字段后重新启动 `./scripts/run_sim.sh`。场景 XML 可通过 MuJoCo `<include>` 引用相对 XML；包含的资产路径按 MuJoCo 规则解析。新场景需要包含当前控制器所需的 Go2 + PiPER 关节、执行器及 IMU；要控制夹爪还需 `finger_joint1/2` 和 `finger1/2` 执行器。

配置中的 `simulation` 管理物理步长、最大步数、图形窗口和初始基座姿态；`controller` 管理 WBC 初始末端目标、站立/趴下关节角、站立增益、过渡时间和姿态就绪阈值；`gripper` 管理双指目标、速度和仿真 PD 参数。程序启动时校验并由仿真器及控制器分别加载同一 YAML。物理步长必须能整除策略周期（当前 0.02 s）。末端目标应处于 `config/teleop.yaml` 的机械臂限幅内；手柄速度与映射仍由该独立文件管理，策略文件、推理周期和训练增益仍由 `policies/go2_piper/deploy.yaml` 管理。DDS 固定本机回环和 Domain 1，仿真命令失效超时等内部保护目前不在 YAML 配置范围内。

可用 `./scripts/run_sim.sh --config /绝对或相对路径/其他配置.yaml` 临时选择配置，`--model PATH` 可临时覆盖场景字段，`--headless` 可临时关闭图形窗口；这些参数不修改 YAML。修改配置后需重启，运行中不热加载。

启动时若检测到唯一的 Xbox 兼容手柄会自动接入，多个手柄时需显式选择，也可使用 `--no-gamepad` 禁用，具体见 `docs/teleop.md`；未启用手柄时使用固定 WBC 指令。现有限制：接触力/机身高度验证、碰撞规划、急停或真实设备安全流程尚未完成。训练 WBC 初始角与原 Python 顺序兼容转换仍保留。模型与实际载荷不同、实机站立/趴下姿态及使能方式未核实，禁止把本仿真参数直接用于实机。

`env -u LD_LIBRARY_PATH` 防止当前 shell 中其他 Cyclone DDS 版本覆盖项目库；`run_sim.sh` 启动各子进程时也会清除该变量。

## DDS 与 ROS 2

本仿真直接使用 DDS，不是 ROS 2 节点。主要 DDS 话题包括 `rt/lowstate`、`rt/lowcmd`、`go2_piper/raw/arm_state`、`go2_piper/raw/arm_command`、`go2_piper/sim/mode_request`、`go2_piper/sim/mode_response` 和 `go2_piper/sim/visualization`，固定隔离在本机回环 DDS Domain 1。`ros2 topic list` 查询 ROS 2 图，不会自动列出这些原生 DDS 话题；若需在 ROS 2 中查看，需要单独实现 DDS 到 ROS 2 的桥接及消息类型适配，当前尚未提供。
