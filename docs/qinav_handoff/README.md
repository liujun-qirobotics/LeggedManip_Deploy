# QiNav 操作技能接入修改清单

在 QiNav 中新增 **1 个接口包和 1 个技能模块**，修改 **4 个已有文件**。下文以 `src/qi_servers/` 为参考布局。版本目录不同，可按函数名和注册表名称定位对应实现。

## 1. 新增源码

以下路径相对 QiNav 根目录。保留现有导航、平台通信和其他技能的实现。

| 新增文件或目录 | 用途与移植注意事项 |
| --- | --- |
| `src/qi_servers/legged_skill_interfaces/` | 引入 CMakeLists.txt、package.xml 和 action/ 下的四个定义。也可从 LeggedManip_Deploy 的 `src/skills/legged_skill_interfaces/` 获取。若已有同名包，逐项比对 Goal、Result、Feedback 和结果码，避免重复建包 |
| `src/qi_servers/nav_server/nav_server/workflow/skills/manipulation.py` | 四个技能共用的异步 Action 客户端。放在接收方技能模块旁，核对相对导入、状态上报和执行器接口 |

## 2. 修改已有文件

以下路径相对 `src/qi_servers/nav_server/`。若版本目录不同，可在 QiNav 根目录搜索现有拍照技能、工作流校验入口和退出处理。

```bash
rg -n 'TakePhoto|SKILL_TYPES|KNOWN_TYPES|make_skill|_MAKERS|tick_until_done|stop_open_video_nodes' src
```

**① package.xml — 增加运行依赖**

```xml
<exec_depend>legged_skill_interfaces</exec_depend>
<exec_depend>action_msgs</exec_depend>
```

**② nav_server/workflow/compiler.py — 登记节点类型**

在 `SKILL_TYPES` 原有集合中追加以下四个大小写敏感的名称。当前版本会据此生成 `KNOWN_TYPES` 并生成执行状态列表。其他版本如有独立白名单或状态列表，需同步登记。保留节点的 `id`，从 `data.params` 读取参数。

```python
"MoveEndEffector", "ApproachObject", "GraspObject", "PlaceObject",
```

**③ nav_server/workflow/skills/factory.py — 绑定节点构造函数**

```python
from nav_server.workflow.skills.manipulation import ACTIONS, make as make_manipulation
```

在原有 `_MAKERS` 字典定义中增加一行，保留其他技能映射。

```python
**dict.fromkeys(ACTIONS, make_manipulation),
```

若接收方使用分支或注册器，分别把四个名称绑定到 `make(node_id, type_name, params, node, status_pub, board=None)`。只登记白名单会导致当前版本走默认跳过分支，工作流可能显示成功却没有发送动作。

**④ nav_server/workflow/bt.py — 退出时取消活动目标**

```python
from nav_server.workflow.skills.manipulation import cancel_active
```

在 `WorkflowBehaviorTree.tick_until_done()` 的 finally 内、原有 `stop_open_video_nodes(...)` 之前加入以下调用。保留后续清理逻辑。

```python
cancel_active(self.node, _spin_for)
```

取消流程需要 ROS 上下文和执行器仍然可用。若接收方没有 `_spin_for(node, seconds)`，使用已有执行器限时处理回调。若暂停仅停止 tick、进程仍存活，暂停入口也要触发取消。避免为同一节点再创建一个执行器。

## 3. 适配 manipulation.py

| 位置 | 需要对接的逻辑 |
| --- | --- |
| `ACTIONS`、`_goal`、`_client` | 按 type 选择接口及地址，校验字段、数组长度、数值、时长和四元数。按 ROS 节点缓存客户端 |
| `initialise`、`report` | 依赖 skills/common.py 的 PHASE_* 和 publish_skill_status，以及 board.snapshot()、set_status()。顺序任务中前序 GoToGoal 若为 running 或 failed 则拦截操作。无 board 时该检查不生效 |
| `poll`、`finish` | 每次只发一个目标，等待时返回 RUNNING。只有 ROS SUCCEEDED 且 result_code=0 才返回 SUCCESS。其他结果返回 FAILURE，避免继续放置 |
| `request_stop`、`_late_acceptance`、`terminate`、`cancel_active` | 处理超时、接收前取消、节点失效与工作流退出。核对接收方是否提供 node.workflow_executor.spin_once，以及暂停如何结束当前叶节点 |

### 技能类型与 Action 映射

| 工作流 type | ROS 2 Action 名称 | data.params 字段 |
| --- | --- | --- |
| MoveEndEffector | `/skills/move_end_effector` | `target_pose`、`duration_sec` |
| ApproachObject | `/skills/approach_object` | `object_id: string`、`object_position: float32[3]`、`target_yaw: float32` |
| GraspObject | `/skills/grasp_object` | `object_id`、`object_position` |
| PlaceObject | `/skills/place_object` | `object_id` |

GraspObject 接收地图 X、Y 和相对参考地面的高度，单位为米。停稳后，技能层从 `map → base_link` 获取平面位置与航向，从 `/mujoco/sim/base_pose` 获取机身高度、横滚和俯仰。数据缺失或超过 0.5 秒将中止抓取。PlaceObject 仅接收物体 ID，抓取后由 QiNav 先导航至桶前并调用 ApproachObject 对齐 TrashBin_01，再由技能按当前定位计算桶口上方的释放目标。定位有效期同抓取，启动放置后该记录即被消耗。

更新接口包后重新构建、加载环境并重启客户端。旧工作流须删除放置位置字段，并转换抓取坐标。MoveEndEffector 的 x、y 相对 link0，z 为世界高度。末端位姿按 [x, y, z, qw, qx, qy, qz] 传递。工作流节点 id 与 object_id 分别标识执行节点和操作对象，抓取与放置同一物体时应使用不同节点 id 和相同 object_id。

## 抓取前的导航交接

在 QiNav 的 `workflow/bt.py` 中，仅为带 `approach_handoff_m` 的二维 GoToGoal 启用 `workflow/skills/approach_navigation.py`。苹果工作流将该值设为 0.40 m。当前目标的地图位置误差进入此范围且反馈剩余路径不超过 0.60 m 时，客户端请求取消该导航目标。只有取消响应包含同一目标 ID 且收到 CANCELED 终态，才把本次主动交接视为成功。导航正常成功也可继续。外部取消和导航失败均不能触发对准。

在 `skills/manipulation.py` 注册 ApproachObject，按标量传递 target_yaw（名义停车点的地图航向，弧度，仅用于限定局部修正范围，实际朝向由机器人到物体的方向决定），物体坐标与后续抓取一致。仅在紧接 ApproachObject 的导航节点启用提前交接。对准超时或超出局部修正范围返回 7 ALIGNMENT_FAILED，顺序树停止，不执行抓放。
