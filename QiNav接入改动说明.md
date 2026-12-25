# QiNav 导航与四足机械臂技能接入改动说明

本文供 QiNav 维护者移植和审查。以 QiNav 工作区的 `b9aaccc` 为对照，以下路径均相对 QiNav 根目录。共涉及 **6 个已有文件、8 个新增文件**，包括工作区内已调整的 Go2 参数。不同版本可按下文的类名、函数名和参数名定位，无需覆盖整份源码。

## 1. 调用关系与职责

```text
工作流 JSON
  │
  ├─ compiler.py 识别节点类型
  └─ bt.py 组织行为树
       ├─ GoToGoal ──→ Nav2 NavigateToPose
       │                 └─ approach_navigation.py 判断提前交接并等待取消结果
       └─ factory.py ──→ manipulation.py 发送 ROS 2 Action Goal
                            ↓
                   LeggedManip_Deploy 技能服务
                   接近对准 / 视觉抓取 / 放置 / 末端移动
                            ↓
                   Action 终态、result_code、message
                            ↓
                   QiNav 更新节点状态，行为树决定下一步
```

QiNav 持有导航目标并决定何时结束导航。LeggedManip_Deploy 在接近技能启动后接管短距离运动，负责视觉识别、抓取点选择、轨迹和 WBC 指令。QiNav 无需加载 YOLO、GG-CNN 或策略模型。两端共享 Action 类型，使用同一 ROS 2 通信域。

三目标示例见 [three_objects_workflow.json](docs/examples/three_objects_workflow.json)。每个目标依次执行 GoToGoal、ApproachObject、GraspObject、PlaceObject。根节点为 Sequence，因此任一步失败都会停止本轮顺序执行。MoveEndEffector 可独立调用。

## 2. 导航配置改动（2 个已有文件）

### 2.1 `src/nav2d_core/launch/nav_robot.launch.py`

在 `generate_launch_description()` 声明 `occupy_hold_sec`，在 `build_robot_actions()` 转为浮点数，校验为有限正数，传给 `nav_goal_occupy` 包的 `goal_occupy_node`。原先固定 2 秒，现在默认仍为 2 秒，三目标启动示例使用 `occupy_hold_sec:=3.0`。

该节点使用 /ql/nav/cloud_blocking 与 /ql/nav/global_path 判断路径占用。延长持续占用判定时间可减少短暂点云干扰造成的任务中止，也会延后持续占用的判定。此处没有改变代价地图膨胀半径、障碍物空间范围或避障控制器。若外层另有启动入口，需检查参数是否传至该 launch。

### 2.2 `src/nav2d_core/params/nav2_params_go2.yaml`

下表为 controller_server 下的工作区差异。参数随 Go2 导航配置加载，对使用该配置的普通导航同样生效。移植技能客户端时可独立评估是否沿用这些调参。

| 参数 | 基线 → 当前 | 作用 |
|---|---|---|
| required_movement_radius | 0.50 → 0.15 m | 进度检查器确认有效平移所需的距离，降低慢速前进被判卡住的概率 |
| movement_time_allowance | 10 → 20 s | 放宽完成上述平移的时间，长时间原地旋转仍可能失败 |
| xy_goal_tolerance | 0.50 → 0.10 m | 收紧 Nav2 正常到点的位置容差 |
| yaw_goal_tolerance | 0.25 → 0.1754 rad | 正常到点航向容差约 10.05° |
| rotate_to_heading_angular_vel | 1.2 → 0.3 rad/s | 降低控制器转向对齐时的角速度，不代表全部转向指令的统一上限 |

## 3. 工作流与技能客户端（4 个已有文件、2 个新增文件）

以下路径相对 `src/qi_servers/nav_server/`。

| 文件 | 改动位置与作用 |
|---|---|
| `package.xml` | 新增运行依赖 legged_skill_interfaces 和 action_msgs，分别提供技能类型与 ROS 2 目标状态常量。 |
| `nav_server/workflow/compiler.py` | 在 SKILL_TYPES 加入四种操作节点，允许工作流编译器识别 JSON 的 type。仅加此项尚不能执行技能。 |
| `nav_server/workflow/skills/factory.py` | 将 ACTIONS 的四种类型注册到 _MAKERS，共用 make_manipulation 创建行为树叶节点。移植时保留其他技能注册项。 |
| `nav_server/workflow/bt.py` | ir_to_behaviour 仅对提供 approach_handoff_m 的 GoToGoal 包装 goto_factory。工作流终止清理时调用 cancel_active，处理尚在执行的操作技能。 |
| `nav_server/workflow/skills/approach_navigation.py`（新增） | 包装 2D 导航行为，读取当前目标反馈，计算距离、剩余路径和航向误差，满足条件时申请取消并确认结果。详见第 4 节。 |
| `nav_server/workflow/skills/manipulation.py`（新增） | 定义 ACTIONS、参数校验、ActionClient 缓存、异步请求与取消、结果判断和节点状态上报。详见第 5 节。 |

## 4. 提前交接的具体规则

只有 GoToGoal 的 data.params 包含 `approach_handoff_m` 时才启用。半径 r 必须大于 0 且不超过 0.60 m。仅建议在后续紧接 ApproachObject 的 2D 航点使用。代码根据参数启用，不自动检查下一节点类型。

| 目标 | 航点 yaw 与接近 target_yaw（rad） | 到航点直线距离上限 | 剩余路径上限 | 航向误差上限 |
|---|---:|---:|---:|---:|
| 苹果 | -3.10668607 | 0.36 m | 0.56 m | 20° |
| 香蕉 | -1.722827 | 0.16 m | 0.36 m | 20° |
| 易拉罐 | -1.840206 | 0.16 m | 0.36 m | 20° |

1. `_near_goal()` 校验目标 ID 和坐标系。到航点的 XY 距离须 ≤ r，Nav2 剩余路径须在 0 至 r + 0.20 m 内。两项同时限制可避免隔墙或绕路时仅因直线距离短而交接。
2. 从当前姿态和目标姿态四元数提取 yaw，计算跨 ±π 的最短角差。新增的 20° 常量位于此函数。比如 +179° 与 -179° 相差 2°。若当前误差为 45°，即使已经进入半径，仍让 Nav2 继续控制。
3. `update()` 仅在导航运行中、满足条件的反馈距今不足 0.4 秒、无外部取消或失败时发起取消。日志中的 yaw error 是请求停止时的反馈误差。等待停止超过 5 秒返回失败。
4. `_finish_from_result()` 只有在本次主动取消得到对应目标 ID 的确认且 Nav2 终态为 CANCELED 时，才将这次交接判为成功。其他终态交给原导航逻辑处理。Nav2 自然到点仍可正常完成。

20° 只约束提前取消的时刻。停车惯性可能改变最终航向。GoToGoal.yaw 表示地图系目标航向，ApproachObject.target_yaw 用于约束名义观察点，技能实际根据机器人与物体的相对方向精调。调整观察方向时应同步计算航点 XY，保持物体位置、观察距离和航向一致。

## 5. Action 接口包与执行语义（6 个新增文件）

以下路径相对 `src/qi_servers/legged_skill_interfaces/`。接口源位于 LeggedManip_Deploy 的 [src/skills/legged_skill_interfaces](src/skills/legged_skill_interfaces)。QiNav 工作区保留同名接口包，便于单独构建。

| 文件 | 作用与调用约定 |
|---|---|
| `package.xml` | 声明 ament_cmake 构建方式、rosidl 生成和运行依赖及接口包分组。 |
| `CMakeLists.txt` | 通过 rosidl_generate_interfaces 注册四份 Action，导出运行依赖。新增 Action 时也要更新此清单。 |
| `action/ApproachObject.action` | /skills/approach_object，接收 object_id、object_position[3]、target_yaw。XY 为 map 坐标，Z 为相对参考地面的高度，单位米，航向用弧度。 |
| `action/GraspObject.action` | /skills/grasp_object，接收 object_id 和 object_position[3]。由部署侧完成视觉定位与闭爪，QiNav 不传入抓取角或深入量。 |
| `action/PlaceObject.action` | /skills/place_object，仅接收 object_id。当前技能使用上次成功抓取记录的目标原位放置。QiNav 副本首行仍是旧版左右箱注释，两端消息字段一致。 |
| `action/MoveEndEffector.action` | /skills/move_end_effector，接收 target_pose[7] 和 duration_sec。顺序为 x、y、z、qw、qx、qy、qz。XY 相对 link0，Z 为仿真世界高度，时长 0.2～30 秒。 |

### 5.1 参数与结果

客户端要求 data.params 的键与 Goal 字段完全一致，检查非空 ID、数组长度、数值有限性和四元数模长。四个接口的 Feedback 均为空。QiNav 自行上报运行、完成、失败状态，无需接收技能内部阶段。

只有 ROS 2 终态为 SUCCEEDED 且 result_code 为 0 才返回行为树 SUCCESS。结果消息 message 携带原因。结果码 1 为手柄接管，2 为取消，3 为 WBC 不可用，4 为控制会话失败，5 为目标无效，6 为内部错误，7 为对准失败（仅 ApproachObject）。技能成功本身不能证明物体已经被物理夹起。

### 5.2 超时与中断

服务发现和目标接受各等待 5 秒，接受后执行上限 120 秒，常规取消确认窗口 2 秒。工作流退出清理另有最多 0.6 秒的轮询窗口。若目标迟到接受，客户端会尝试继续取消。上一目标停止状态未确认时阻止覆盖活动目标，避免重复下发。手柄接管导致技能失败后，当前 Sequence 不会因手柄回中自动恢复。

## 6. 交接与构建范围

- 在不同版本中按第 3 节的注册点合并代码，保留对方已有技能和导航工厂。只复制新增 Python 文件会遗漏编译器、工厂与退出清理逻辑。
- 同步接口时保持两端包名、类型名、字段顺序及常量一致。不要在同一个 colcon 工作区放入两份同名包。接口或客户端变更后在 QiNav 根目录构建，导航配置变更时一并构建 nav2d_core。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select legged_skill_interfaces nav_server nav2d_core
source install/setup.bash
```

- 上述命令适用于已具备其余依赖的 QiNav 工作区。重新启动 workflow_bt 才能加载新的 Python 逻辑。若修改了导航启动参数或 YAML，需重启对应导航进程。仅编辑工作流 JSON 时重新发起工作流即可。
- [三目标工作流](docs/examples/three_objects_workflow.json) 和 [启动说明](docs/三目标抓放联调.md) 位于 LeggedManip_Deploy。平台编辑器、MQTT 转发、系统服务、证书以及工作区其他未归属的第三方目录不在这份源码移植清单内。
