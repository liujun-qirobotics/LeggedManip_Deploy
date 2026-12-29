# 管控平台、QiNav 与 LeggedManip_Deploy 任务编排及接口对接说明

面向管控平台前端、平台服务端、QiNav 和机器人技能开发人员。以下以 Go2 + PiPER 在 MuJoCo 住宅内抓取易拉罐并投桶为例，说明任务如何从编辑器下发到机器人，以及执行结果如何回传。

**接入结论**　平台编排一张工作流，QiNav 按顺序调用技能。单个抓取节点只传 `object_id` 和 `object_position`。若业务要求“捡起并投入垃圾桶”，还需要导航、对齐、返桶和放置节点。建议编辑器提供一键生成这组节点的模板。

**验证范围**　住宅工作流已通过本地 QiNav 调用。本文按当前 QiNav 工作区的代码说明接口，平台编辑器设计属于接入建议。平台端到端下发、回显和异常恢复仍需联调。第 9 节可直接用作会议议程。

## 1. 谁负责什么

```text
管控平台编辑器         选择设备、地图、物体和目的地，生成有序工作流
       ↓ 工作流对象，平台内部保存和发布接口待定
平台服务端             分配任务 ID，封装 taskGo，发送 MQTT 命令
       ↓ robot/{sn}/cmd
QiNav MQTT 网关        转换为 /slam/navigation/execute 服务请求
       ↓ NavigationExecute，api_id = 1008
QiNav 工作流执行器      加载地图、定位、编译行为树，逐个执行节点
       ├─ GoToGoal ─────────────→ Nav2 → /cmd_vel
       └─ 四种操作节点 ──────────→ ROS 2 Action → LeggedManip_Deploy 技能管理器
                                          ↓
                              指令协调与 WBC → Go2 + PiPER
```

回传方向为技能最终结果 → QiNav 行为树节点状态 → 任务进度及生命周期 → `robot/{sn}/status` → 平台。导航到点、抓取动作完成、整单结束是三个独立事件。平台只需跟踪任务和节点，无需逐步发送夹爪开合或关节控制命令。

| 责任方 | 应提供或维护的内容 |
|---|---|
| 平台前端 | 节点面板、地图选点、参数校验、模板展开、节点状态和失败原因展示 |
| 平台服务端 | 机器人与地图绑定、执行批次 ID、指令投递、回执关联、权限和重复请求处理 |
| QiNav | 任务解析、导航定位、节点注册与调度、Action 客户端、取消和失败传播 |
| LeggedManip_Deploy | 目标类别映射、腕部感知、对齐、轨迹、夹爪、控制权与安全限制、最终结果 |

## 2. 平台如何编排子任务

### 2.1 建议提供的三个模板

| 用户意图 | 展开顺序 | 示例 |
|---|---|---|
| 抓取后保持 | 物体前导航 → 物体对齐 → 抓取 | 结束时仍持物，需明确后续处置 |
| 抓取后放回原位 | 物体前导航 → 物体对齐 → 抓取 → 放置 | [三目标原位工作流](docs/examples/home_three_objects_in_place.json) |
| 抓取后投桶 | 物体前导航 → 物体对齐 → 抓取 → 桶前导航 → 桶口对齐 → 放置 | [单罐投桶](docs/examples/home_can_only.json) · [三目标投桶](docs/examples/home_three_objects.json) |

三目标投桶按苹果、香蕉、易拉罐依次重复六步，共 18 个叶节点。建议使用一个 `Sequence` 串行执行。每一轮先完成放置，再开始下一个目标。一个节点失败时停止后续步骤，避免空抓后继续投桶。当前接口没有通用的“捡垃圾”复合 Action。

### 2.2 编辑器表单与数据来源（建议）

1. **任务级**选择机器人、地图及版本。切换地图时要求重新确认全部航点和物体位置。画布节点坐标只用于排版。
2. **目标级**选择“易拉罐 01”等业务名称，读取对象记录中的 `Can_01`、地图位置和推荐观察航点。用户可调整观察航点并在地图预览朝向箭头。地图点选只能提供 XY，高度另从物体配置读取。
3. **目的地**选择“放回原位”或“客厅垃圾桶”。编辑器据此决定是否生成返桶的两个节点。当前只支持已配置的 `TrashBin_01`。
4. **提交前**展示展开后的实际节点和顺序。物体位置在对齐与抓取之间共享，更新目标时同步修改两处。每次返桶都生成独立的节点 ID，便于恢复和定位错误。

例如用户选择“抓取苹果”，编辑器生成以下抓取叶节点。若只下发这一个节点，必须事先确保机器人已在合适的位置、朝向和控制模式。

```json
{"id":"pick_1","type":"GraspObject","data":{"params":{"object_id":"Apple_01","object_position":[2.55,0.64,0.026]}}}
```

### 2.3 住宅地图示例数据

以下数值仅用于 `f1_mujoco` 对应版本。导航点表示机器人停在哪里，目标位置表示物体在哪里。两者混用会使导航直接驶向物体。

| 对象 ID | `object_position`，m | `GoToGoal` 的 x、y，m | yaw 与 target_yaw，rad | 标称水平距离 |
|---|---|---|---|---|
| Apple_01 | [2.55, 0.64, 0.026] | 1.85168, 0.46466 | 0.246 | 0.72 m |
| Banana_01 | [8.42, 3.27, 0.024] | 7.69236, 2.96236 | 0.4 | 0.79 m |
| Can_01 | [8.41, -3.18, 0.052] | 7.8687, -2.70524 | -0.72 | 0.72 m |
| TrashBin_01 | [0.90, 2.18, 0.30] | 0.90, 1.62 | 1.570796 | 0.56 m |

XY 使用 QiNav 的 `map` 坐标，Z 表示相对参考地面的高度。物体取中心参考高度，垃圾桶取桶口高度。地图正 X 为航向零点，逆时针为正。前端可用度显示，提交时按 `rad = deg × π / 180` 转换一次。建议按 `atan2(目标 y − 航点 y, 目标 x − 航点 x)` 预填朝向，结合可通行区域复核航点。导航末端路径切线可能受障碍物影响。

## 3. QiNav 节点入参与技能调用

### 3.1 参数契约

下表列出每个节点的 `data.params`。四个操作节点的类型与 `legged_skill_interfaces/action/<节点类型>` 同名。QiNav 将参数逐字段构造为 Goal。**四个 Goal 均要求字段集合完全匹配，无默认补齐**。导航节点另走 QiNav 原有逻辑。

| 节点 / 调用入口 | 必填字段 | 含义和约束 |
|---|---|---|
| `GoToGoal` / QiNav 导航 | 推荐统一提供 `x, y, yaw` | 地图航点，单位 m、m、rad。可选 `z` 默认 0。旧格式无 yaw 时支持角度字段 theta，新模板只写 yaw |
| `ApproachObject` / `/skills/approach_object` | `object_id: string`、`object_position: float32[3]`、`target_yaw: float32` | 物体或桶的 ID、目标 XYZ、参考航向 rad。沿用前一导航点的 yaw |
| `GraspObject` / `/skills/grasp_object` | `object_id: string`、`object_position: float32[3]` | 与物体对齐节点一致，视觉模式也要传完整位置 |
| `PlaceObject` / `/skills/place_object` | `object_id: string` | 填本轮抓起的物体 ID。目的地由此前的成功操作确定 |
| `MoveEndEffector` / `/skills/move_end_effector` | `target_pose: float32[7]`、`duration_sec: float32` | 末端位姿和时长，建议限工程调试权限 |

**共同校验**　ID 为非空字符串，按配置保留大小写。数组按固定长度传 JSON 数字，拒绝数字字符串、布尔值和非有限值。显示名称、图标、任务 ID、模型类别、抓取角、置信度和重试次数等都不要塞入操作节点的 `params`。工作流编译成功仍可能在执行到该节点时因多传或少传字段失败，前端和服务端宜在下发前校验整张图。

### 3.2 导航与对齐的交接

`GoToGoal` 可选 `approach_handoff_m`，仅用于 2D 导航。取值大于 0 且不超过 0.60 m，住宅示例为 0.05 m。关闭时省略该字段。它控制机器人距离**导航航点**多近时可请求提前结束导航，目标观察距离由航点布局决定。

QiNav 检查当前 Goal 的同坐标系反馈，要求反馈新鲜度在 0.4 秒内、XY 误差不超过交接半径、剩余路径在 0 到半径加 0.2 m 内、最短航向误差不超过 20°。满足后请求取消 Nav2，最多等待 5 秒确认对应目标已取消。正常导航成功也可进入下一步。平台应以工作流节点结果判断，避免将主动交接误报为用户取消。

`ApproachObject` 根据目标位置和当前定位计算实际朝向。`target_yaw` 用于确定标称观察点及偏移检查。当前视觉模式下苹果和易拉罐的距离范围为 0.59～0.85 m，香蕉为 0.66～0.90 m，桶为 0.43～0.65 m。对齐进入 3° 内停转，稳定期间超过 5° 再调整，稳定 0.5 秒后完成。桶前允许有限前移。导航选点需留足机械臂和底盘操作空间。

### 3.3 抓取和放置之间的状态

- **视觉抓取**　默认从 [技能配置](simulator/config/skills.yaml) 将 Apple_01、Banana_01、Can_01 映射为 apple、banana、blue_can。苹果、香蕉使用分割，蓝罐使用颜色和深度。腕部 RGB-D 与 GG-CNN 提供抓取候选，技能锁定首个有效候选，再执行接近、闭爪和提升。ID 本身不能区分画面中的多个同类实例。地图抓取模式直接使用传入位置。
- **原位放置**　抓取后直接调用同一物体的 `PlaceObject`，复用抓取记录。期间不要自行增加移往其他位置的导航。
- **投桶放置**　抓取成功后导航到桶前，再对齐 `TrashBin_01`。桶位置必须与 `bin_position` 匹配（容差 0.01 m）。成功对齐后调用 `PlaceObject(Can_01)`。当前桶口高 0.30 m，释放净空 0.15 m。仅到达桶前不会切换放置目标，桶对齐失败时应停止。
- **记录生命周期**　技能进程保存最近一次抓取记录，未按平台任务 ID 持久化。新的抓取或其他物体对齐会清除旧记录，放置开始即消费记录。进程重启、任务穿插或放置中断后，禁止直接假定仍能重放该节点。

### 3.4 末端调试节点

```json
{"id":"move_debug","type":"MoveEndEffector","data":{"params":{"target_pose":[0.48,0.0,0.578,1.0,0.0,0.0,0.0],"duration_sec":3.0}}}
```

位姿顺序为 `[x,y,z,qw,qx,qy,qz]`，XY 相对 link0，Z 使用仿真世界高度，位置单位 m。四元数模长平方须在 0.98～1.02 内，时间 0.2～30 秒。技能还会从当前姿态检查速度和工作范围，同一条命令从不同起点执行可能得到不同结果。

## 4. 平台下发完整示例

以下为平台服务端发送至 `robot/{sn}/cmd` 的 MQTT 消息体。`sn` 按网关的 robot_sn 配置，未设置时回退到 robot_id。示例机器人和任务编号需替换。前端交给平台服务端的工作流主体是 `params.workFlowData` 对象，保留字段大小写。平台内部 HTTP 接口由双方另行确定。

```json
{
  "robotId": "demo-go2-01",
  "command": "taskGo",
  "taskId": "demo-can-001",
  "params": {
    "api_id": 1008,
    "nav_mode": 1,
    "map_sync": {"map_name":"f1_mujoco","map_type":1,"cache_policy":1},
    "workFlowData": {
      "version": "1.0",
      "root_node_id": "seq",
      "nodes": [
        {"id":"seq","type":"Sequence"},
        {"id":"goto_3","type":"GoToGoal","data":{"params":{"x":7.8687,"y":-2.70524,"yaw":-0.72,"approach_handoff_m":0.05}}},
        {"id":"align_3","type":"ApproachObject","data":{"params":{"object_id":"Can_01","object_position":[8.41,-3.18,0.052],"target_yaw":-0.72}}},
        {"id":"pick_3","type":"GraspObject","data":{"params":{"object_id":"Can_01","object_position":[8.41,-3.18,0.052]}}},
        {"id":"bin_nav_3","type":"GoToGoal","data":{"params":{"x":0.9,"y":1.62,"yaw":1.5707963267948966,"approach_handoff_m":0.05}}},
        {"id":"bin_align_3","type":"ApproachObject","data":{"params":{"object_id":"TrashBin_01","object_position":[0.9,2.18,0.3],"target_yaw":1.5707963267948966}}},
        {"id":"place_3","type":"PlaceObject","data":{"params":{"object_id":"Can_01"}}}
      ],
      "edges": [
        {"type":"execution","source":"seq","target":"goto_3","order":0},
        {"type":"execution","source":"seq","target":"align_3","order":1},
        {"type":"execution","source":"seq","target":"pick_3","order":2},
        {"type":"execution","source":"seq","target":"bin_nav_3","order":3},
        {"type":"execution","source":"seq","target":"bin_align_3","order":4},
        {"type":"execution","source":"seq","target":"place_3","order":5}
      ]
    }
  }
}
```

- `taskId` 唯一标识一次执行。保存的模板可以复用，同一机器人上的不同执行应分配新 ID。网关负责映射 `task_id`，不重复填入 `params`。
- `api_id=1008` 提交整张工作流。`nav_mode=1` 和 `map_type=1` 使用二维导航和地图。`cache_policy=1` 仅使用机器人已有地图，需提前检查 QiNav 地图目录中的同名资源。平台自动同步地图时另行确认策略 0 的下载地址、校验和及版本。
- `root_node_id` 必须指向存在的根节点。每个 `id` 在图内唯一，`edges` 的 `source` 均为此 Sequence，`target` 指向子节点。`order` 从 0 连续递增，画布位置不决定执行先后。
- 网关将图序列化为 `workflow_json`，通过 `qi_nav_msgs/srv/NavigationExecute` 转交 QiNav。前端无需自行对图做二次 JSON 编码，也无需为每个技能分配 MQTT API 编号。

## 5. 启动与任务受理

| 检查项 | 平台联动时的要求 |
|---|---|
| 机器人侧 | 已启动仿真、雷达与 IMU、腕部 RGB-D、感知、WBC 和技能服务。当前手柄 LB + Y 进入 WBC，摇杆回中。1008 不负责切换 WBC |
| ROS 通信 | 同机进程统一 ROS_DOMAIN_ID（当前 0）及 ROS_LOCALHOST_ONLY（当前 1），仿真使用 MANAGE_LIVOX_DRIVER=false。跨主机部署需另行配置发现范围 |
| 地图 | 确认 QiNav 服务实际读取的地图目录。终端使用的 `$MAPS_DIR` 与后台服务的路径可能不同，需同时检查栅格、定位点云与目标坐标版本 |
| 服务 | 网关和 nav_server 在线，机器人空闲，导航速度接入仿真；确认无其他底盘同时消费控制命令 |

含 `GoToGoal` 的 1008 工作流由 QiNav 管理导航和定位启动，避免同时照搬[终端手动流程](docs/06_腕部视觉与三目标工作流.md)重复拉起导航栈。没有导航节点时会跳过这一启动过程，需要使用定位的技能仍要求已有有效 TF 和状态反馈。

自动定位未成功时，检查 `command_ack` 中的 `data.data.pending_workflow`。若存在待恢复任务，即使 `data.success=false` 也应先引导定位，按 QiNav 定位接口 1022/1021 的处理结果等待续跑，避免重复提交 1008。

**等待时间差异**　手动启动 `workflow_bt` 可设 `goto_settle_sec:=1.0`。当前平台路径的 2D 后端没有显式传该参数，执行器默认等待 5 秒。它是执行器参数，勿写入抓取节点。若需统一时长，由 QiNav 端确认启动配置。

## 6. 平台如何判断执行结果

### 6.1 回传事件与界面映射

网关上行主题为 `robot/{sn}/status`，外层包含 `robotId`、`type`、`data`、`timestamp`。建议按机器人、`data.task_id` 和节点 ID 关联，按事件类型分别更新页面。

| type | 来源或关键字段 | 前端建议 |
|---|---|---|
| `command_ack` | 服务回执，data 中的 api_id、task_id、success、message、可选 data | 显示受理、拒绝或等待定位。不要据此把任务置为完成 |
| `task_progress` | `/ql/nav/task_progress`，task_id、current_node_id、progress、phase、message、可选 nodes | 高亮当前节点，使用 nodes 中的 node_id、type、status、message 更新各步骤 |
| `task_status` | `/ql/nav/task_lifecycle`，task_id、status、error_code | 以生命周期判断整单运行、完成或失败，保留最后一个出错节点 |
| `navigation_status`、`waypoint_reached` | 导航状态或航点事件 | 用于地图和导航展示，到点不能推断物体已抓起 |

节点状态 `pending / running / done / failed` 对应等待、执行中、已完成、失败。操作 Action 仅返回最终结果，无内部阶段百分比。若节点快照缺失，保留已知状态并标记更新时刻。示例中 `goto_3` 完成后应高亮 `align_3`，若 `pick_3` 失败，返桶与放置节点保持未执行。

**成功的边界**　QiNav 客户端要求 ROS Action 终态为 `SUCCEEDED`（4）且 `result_code=0`。这表示技能按当前判据执行完成，尚不能独立证实物体一直被夹持或已落入桶内。建议页面显示“抓取动作完成”“放置动作完成”，实际投放核验单独定义。

### 6.2 失败语义

| result_code | 含义 | 建议处置 |
|---|---|---|
| 0 SUCCESS | 技能完成 | 结合 Action 终态推进 |
| 1 MANUAL_TAKEOVER | 手柄接管 | 结束当前技能，提示人工确认 |
| 2 CANCELED | 收到取消 | 结合任务控制记录区分暂停、终止 |
| 3 WBC_UNAVAILABLE | 控制模式或状态不可用 | 检查 WBC 和反馈 |
| 4 SESSION_FAILED | 无法取得或维持技能控制权 | 排查并发控制、协调节点 |
| 5 INVALID_GOAL | 参数或执行条件不满足，也可能是运行中保护退出 | 展示原始原因，检查位姿、视觉和保护限制 |
| 6 INTERNAL_ERROR | 技能内部异常 | 保留任务、节点、时间和日志 |
| 7 ALIGNMENT_FAILED | 仅对齐节点，未达到对齐条件 | 检查定位、观察距离和朝向 |

Goal 拒绝、服务不可达或客户端超时可能没有技能结果码。当前客户端将状态、结果码和原因组成节点消息，如 `status=6 result_code=7 …`。MQTT 层未保证逐项提供结构化结果，前端应保留消息原文，避免靠匹配错误文案驱动重试。

客户端等待服务发现和 Goal 接受各 5 秒，执行时限 120 秒，取消等待 2 秒。工作流退出清理另有有限等待，超时后需确认机器人已停止相关动作。操作节点还会检查之前的导航状态，防止在导航未完成或失败时误执行抓取。

## 7. 人工介入、暂停与恢复

| 场景 | 当前行为与限制 | 建议的业务规则 |
|---|---|---|
| 手柄介入 | 操作技能终止并返回接管结果，手柄回中不会续跑该技能 | 显示“人工接管”，确认物体和机器人状态后再决定下一步 |
| 1063 暂停 / 1064 恢复 | QiNav 停止并重建行为树，按节点记录跳过已完成步骤，未完成节点可能被重新调用 | 对齐中可重新检查位置。闭爪、持物、释放期间中断时先人工核对 |
| 1002 急停 / 1003 解锁 | 解锁与工作流恢复是独立操作。工作流恢复使用 1009，普通平铺任务恢复使用 1004 | 禁止解锁即自动发起新抓取 |
| 1012 关闭 | 工作流退出时尝试取消活动技能 | 重新启动前核对持物状态、定位和控制权 |

例如 `pick_3` 已完成、`bin_nav_3` 中断。如果技能进程未重启且仍夹持易拉罐，可评估继续返桶。若技能进程已重启，QiNav 即使记得抓取已完成，也无法重建放置所需的抓取记录。建议将此情形标为“待人工处理”。

平台任务 ID、工作流节点 ID、物体 ID、ROS Goal UUID 和技能控制权编号各自独立。现有四个 Goal 未传入 task_id 或执行批次。若需要跨进程追踪，建议 QiNav 记录任务、节点、Goal UUID 对照关系，避免在 `params` 中临时追加字段。

## 8. QiNav 代码交接清单

以下路径相对 QiNav 工作区，以当前本机改动为准。跨版本合并时按功能定位注册点，保留同事已有的其他技能、导航工厂和参数。平台网关复用现有 1008 入口。

### 8.1 导航配置改动（2 个已有文件）

#### 8.1.1 `src/nav2d_core/launch/nav_robot.launch.py`

在 `generate_launch_description()` 声明 `occupy_hold_sec`，在 `build_robot_actions()` 转为浮点数，校验为有限正数，传给 `nav_goal_occupy` 包的 `goal_occupy_node`。原先固定 2 秒，现在默认仍为 2 秒。

该节点使用 /ql/nav/cloud_blocking 与 /ql/nav/global_path 判断路径占用。延长持续占用判定时间可减少短暂点云干扰造成的任务中止，也会延后持续占用的判定。此处没有改变代价地图膨胀半径、障碍物空间范围或避障控制器。若外层另有启动入口，需检查参数是否传至该 launch。

#### 8.1.2 `src/nav2d_core/params/nav2_params_go2.yaml`

下表为 controller_server 下的工作区差异。参数随 Go2 导航配置加载，对使用该配置的普通导航同样生效。移植技能客户端时可独立评估是否沿用这些调参。

| 参数 | 基线 → 当前 | 作用 |
|---|---|---|
| required_movement_radius | 0.50 → 0.15 m | 进度检查器确认有效平移所需的距离，降低慢速前进被判卡住的概率 |
| movement_time_allowance | 10 → 20 s | 放宽完成上述平移的时间，长时间原地旋转仍可能失败 |
| xy_goal_tolerance | 0.50 → 0.10 m | 收紧 Nav2 正常到点的位置容差 |
| yaw_goal_tolerance | 0.25 → 0.1754 rad | 正常到点航向容差约 10.05° |
| rotate_to_heading_angular_vel | 1.2 → 0.3 rad/s | 降低控制器转向对齐时的角速度，不代表全部转向指令的统一上限 |

### 8.2 工作流与技能客户端（4 个已有文件、2 个新增文件）

以下路径相对 `src/qi_servers/nav_server/`。

| 文件 | 改动位置与作用 |
|---|---|
| `package.xml` | 新增运行依赖 legged_skill_interfaces 和 action_msgs，分别提供技能类型与 ROS 2 目标状态常量。 |
| `nav_server/workflow/compiler.py` | 在 SKILL_TYPES 加入四种操作节点，允许工作流编译器识别 JSON 的 type。仅加此项尚不能执行技能。 |
| `nav_server/workflow/skills/factory.py` | 将 ACTIONS 的四种类型注册到 _MAKERS，共用 make_manipulation 创建行为树叶节点。移植时保留其他技能注册项。 |
| `nav_server/workflow/bt.py` | ir_to_behaviour 仅对提供 approach_handoff_m 的 GoToGoal 包装 goto_factory。工作流终止清理时调用 cancel_active，处理尚在执行的操作技能。 |
| `nav_server/workflow/skills/approach_navigation.py`（新增） | 包装 2D 导航行为，读取当前目标反馈，计算距离、剩余路径和航向误差，满足条件时申请取消并确认结果。见第 3 节。 |
| `nav_server/workflow/skills/manipulation.py`（新增） | 定义 ACTIONS、参数校验、ActionClient 缓存、异步请求与取消、结果判断和节点状态上报。见第 6 节。 |

### 8.3 独立接口包（6 个新增文件）

QiNav 路径为 `src/qi_servers/legged_skill_interfaces/`，与 LeggedManip_Deploy 的 [接口源文件](src/skills/legged_skill_interfaces/action)同步。

| 文件 | 用途 |
|---|---|
| `package.xml` | 声明 ament_cmake、rosidl 生成与运行依赖，以及接口包分组 |
| `CMakeLists.txt` | 注册四个 Action，生成供客户端导入的类型 |
| `action/ApproachObject.action` | 地图目标、航向、对齐结果及专用错误码 7 |
| `action/GraspObject.action` | 抓取物体 ID 和三维参考位置 |
| `action/PlaceObject.action` | 仅携带被抓物体 ID。旧副本关于左右箱的注释需与第 3 节语义同步 |
| `action/MoveEndEffector.action` | 七维末端位姿和运动时长 |

同步包名、字段顺序、类型和结果常量。同一工作区只保留一份同名接口包。已有其余依赖的 QiNav 工作区可在根目录构建。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select legged_skill_interfaces nav_server nav2d_core
source install/setup.bash
```

更新客户端后重启工作流执行进程，导航 YAML 或启动文件变更后重启相应导航服务。仅修改工作流 JSON 时重新下发即可。后台服务需加载新安装树，当前终端 source 不会改变已启动服务的环境。

### 8.4 核对平台链路的现有入口

| QiNav 文件或目录 | 会前核对内容 |
|---|---|
| `docs/nav_server_api.md` | 1008、地图同步、定位、任务控制和恢复语义 |
| `src/qi_servers/nav_mqtt_gateway/nav_mqtt_gateway/mqtt_codec.py`、`mqtt_adapter.py` | 命令解码、主题、任务 ID 映射、状态事件封装 |
| `src/qi_servers/nav_server/nav_server/` 下的 `nav_server/nav_server_main.py`、`workflow/controller.py` | 请求分派、工作流编译、定位前置条件、待恢复任务 |
| 同目录下的 `nav_server/backend_2d.py`、`workflow/skills/common.py` | 执行器启动参数、节点状态记录和上报 |

## 9. 会议待决策项

| 优先级 | 需要定下的问题 | 建议与牵头方 |
|---|---|---|
| P0 | 当前平台能否完整保存和下发四种新节点、数组和 execution 顺序？ | 前端和服务端共同对照第 4 节做一次导入、保存、导出，逐字段比对 |
| P0 | 用户看到六个步骤还是一个“捡拾投桶”节点？ | 前端提供可展开模板，底层保持六个稳定 ID，失败时定位到子步骤 |
| P0 | 谁维护物体位置、观察航点、地图版本和桶口高度？ | 平台维护版本绑定的对象表，机器人侧提供能力清单。地图变更后使旧模板待复核 |
| P0 | 机器人未定位、未进入 WBC 或已被占用时，是否允许提交？ | QiNav 与部署侧定义就绪条件，平台区分拒绝和等待定位，明确超时及撤销入口 |
| P0 | 手柄介入、夹持中暂停、断线重发时如何避免重复闭爪或释放？ | QiNav 和平台确认执行 ID、去重规则与可恢复节点。持物状态未知时人工确认 |
| P0 | 业务成功是动作完成还是实际入桶？ | 业务方确定验收依据。若要求实际投放，需另定义传感器核验和失败结果 |
| P1 | 能否结构化返回节点错误码、原因和 Goal UUID？ | QiNav 与服务端约定字段及兼容策略，前端保留原始错误详情 |
| P1 | 多个同类物体、多个桶和任意放置点怎样选择？ | 当前先限定已登记目标和单桶。扩展时讨论实例关联及显式放置目标接口 |
| P1 | 平台路径是否同步 1 秒导航等待？是否开放末端调试节点？ | QiNav 确认等待参数，前端与权限负责人确认工程模式入口 |

**建议首轮联调验收**　先用单罐模板确认六步顺序、地图定位和终态回显，再覆盖缺字段拒绝、抓取失败停止后续节点、人工接管和返桶途中暂停。最后下发三目标任务，确认每轮的物体 ID、桶对齐、放置结果与失败节点均能独立追溯。
