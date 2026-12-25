# QiNav 操作技能接入约定

LeggedManip_Deploy 已提供四个 ROS 2 Action 服务端。QiNav 负责任务顺序、导航和失败分支，操作技能在 LeggedManip_Deploy 内执行。本文定义双方接入约定。本机 QiNav 已注册四个节点，跨版本源码增改清单见 [交接说明](qinav_handoff/README.md)。

## 1. 交付与调用

交付 [legged_skill_interfaces](../src/skills/legged_skill_interfaces) 整个包。双方保持 Action 接口定义一致，客户端在已编译工作空间中加载接口即可。仅编译接口包不会自动注册工作流节点。

| 平台节点 type 与 Action 类名 | ROS 2 名称 | data.params 必填字段 |
| --- | --- | --- |
| MoveEndEffector | `/skills/move_end_effector` | `target_pose: float32[7]`、`duration_sec: float32` |
| ApproachObject | `/skills/approach_object` | `object_id: string`、`object_position: float32[3]`、`target_yaw: float32` |
| GraspObject | `/skills/grasp_object` | `object_id: string`、`object_position: float32[3]` |
| PlaceObject | `/skills/place_object` | `object_id: string` |

[四个独立节点的 JSON 样例](examples/qinav_skill_nodes.json) 可供平台和客户端对照字段。样例使用 F1-1205 地面高度，不能直接作为整张工作流下发。抓取和放置使用同一物体标识，分别定义不同节点 ID。物体标识不会触发识别或创建物体。

- GraspObject 接收地图 X、Y 和相对参考地面的高度，单位为米。停稳后，技能层从 `map → base_link` 获取平面位置与航向，从 `/isaac/base_pose` 获取机身高度、横滚和俯仰。数据缺失或超过 0.5 秒将中止抓取。PlaceObject 仅接收物体 ID，使用最近一次成功抓取的同一物体地图点，按当前定位重新计算放置目标。定位有效期同抓取，启动放置后该记录即被消耗。
- MoveEndEffector 的 X、Y 相对 link0，Z 为世界高度。
- 末端位姿顺序为 `[x,y,z,qw,qx,qy,qz]`。四元数归一化，时长 0.2～30 秒。服务端按当前已应用目标检查轨迹速度，时长过短即使已接收也可能中止。
- 四个服务共用一个忙标志。每次只发一个目标。Action 不发布阶段进度，QiNav 可在等待期间显示 running，结束时读取结果。

## 2. QiNav 接入位置

以下路径相对 QiNav 的 `src/qi_servers/nav_server/nav_server/workflow/`。本机已接入，表中当前行为描述的是原有机制。

| 文件 | 当前行为 | 接入要求 |
| --- | --- | --- |
| compiler.py | 用 SKILL_TYPES 构成类型白名单，从 data.params 读参数 | 登记表中四个 type，保留原节点 id。未登记会报未知节点类型 |
| bt.py | GoToGoal 单独构造，其余技能经 KIND_PRINT 分支调用 make_skill | 复用已有分发，按 Sequence 串联导航与操作 |
| skills/factory.py | _MAKERS 按名称选构造函数，缺项时走 make_skip | 四个名称分别映射到对应 Action 行为，避免跳过后被记为成功 |
| skills/common.py | WorkflowSkill 同步执行 runner，上报 failed 后仍可返回 SUCCESS | 复用状态上报格式，为操作技能单独实现异步行为，失败返回 FAILURE |
| controller.py | 软暂停恢复时重建树，跳过已完成节点和已被后续执行越过的失败节点 | 中断时取消活动目标，恢复前核对未完成节点能否重发 |

现有 TakePhoto 通过 HTTP POST 调用相机。新节点直接用 rclpy ActionClient。四个节点共用一个异步行为实现，按类型绑定 Action 类和地址。平台编辑器同步增加对应节点、参数校验和结果展示。

## 3. 一次调用如何执行

以 `GoToGoal(A) → ApproachObject → GraspObject → PlaceObject → GoToGoal(B)` 为例。

1. QiNav 确认导航 A 成功，结束速度输出并等待停稳。建议连续 0.3 秒核对里程计水平速度小于 0.03 m/s、角速度绝对值小于 0.05 rad/s。阈值为联调建议，需实测确认。导航失败不得发起抓取。
2. 叶节点 initialise 保存工作流执行标识、节点 id 和本次尝试编号。update 非阻塞检查服务就绪，只调用一次 send_goal_async。等待接收或结果时返回 RUNNING，禁止在每个 tick 重发。
3. 收到接收响应后记录 Goal UUID，调用 get_result_async。若被拒绝，记录 REJECTED 并返回 FAILURE。拒绝没有自定义结果码。服务端要求 WBC 模式、反馈新鲜、命令有效且无其他技能执行。
4. 技能管理器向指令协调节点申请控制权，开始时清空旧导航指令，执行期间协调节点忽略新的导航速度。内部控制编号不传给 QiNav。手柄优先，操作后技能终止。
5. 仅当 ROS 状态为 SUCCEEDED 且 result_code 为 0 时，将节点记为 done，抓取完成后放回抓取点，放置完成再开始导航 B。

客户端无需直接发布 WBC 目标。WBC 模式由部署侧准备。若希望在 QiNav 中额外订阅 /wbc/status，需再引入 legged_wbc_interfaces。仅调用 Action 时只需技能接口包。

## 4. 结果、暂停与异常

两个返回字段为 `uint8 result_code` 和 `string message`。按状态与数字码分支，原样保留 message 用于诊断。

| 结果 | 工作流处理 |
| --- | --- |
| 0 SUCCESS | 仅表示 WBC 应用最终目标，抓放还包含夹爪指令下发。未验证实际末端收敛、持物或释放 |
| 1 MANUAL_TAKEOVER | 上报手柄中断并结束本次技能。松开手柄不自动续执行 |
| 2 CANCELED | 由暂停或取消触发时交回工作流控制器，不标记完成 |
| 3 WBC_UNAVAILABLE | 检查模式、反馈及最终指令确认 |
| 4 SESSION_FAILED | 协调节点未能授予或确认释放控制权 |
| 5 INVALID_GOAL | 检查工作空间、中间点、四元数与运动时长 |
| 6 INTERNAL_ERROR | 记录服务端异常，停止本次序列 |

**失败示例**　抓取时手柄接管，客户端收到 ABORTED 和 1，发布 failed 并返回 FAILURE。顺序节点不再执行导航 B 和放置。若需人工重试，由上层显式发起新的尝试。

**暂停示例**　平台暂停时，QiNav 停止推进并向当前 Goal 发 cancel_goal_async。若接收响应尚未返回，保留取消意图，在取得句柄后取消。取消请求被接受后仍需等待最终结果。技能没有原地续跑接口。恢复时已完成的节点跳过，未完成技能在确认旧目标结束、机器人状态允许且未产生重复操作风险后从头调用。夹爪已动作但结果不明时交由人工确认。

**超时与并发**　分开设置服务发现、接收、执行和取消等待的时限。执行超时后请求取消。未确认旧目标终止前禁止推进或重发。迟到回调必须匹配执行标识、节点 id、尝试编号和已知 Goal UUID。取消与成功同时发生时记录真实终态，暂停期间不启动下一节点。

## 5. 对接验收

在 LeggedManip_Deploy 根目录执行以下命令检查四个示例与已构建的 Action 类型。无需启动机器人。

```bash
source scripts/setup_sim_env.sh
/usr/bin/python3 -B src/skills/legged_skill_interfaces/test/check_qinav_examples.py
```

后续联调分别验证正常串联、抓取失败、手柄中断、平台暂停与取消、重复发送和服务失联。对每项核对工作流节点状态、Action 终态、后续节点是否被调用。终端单技能命令见 [手动测试指南](部署侧手动测试指南.md)。

## 抓取前的导航交接

在 QiNav 的 `workflow/bt.py` 中，仅为带 `approach_handoff_m` 的二维 GoToGoal 启用 `workflow/skills/approach_navigation.py`。苹果工作流将该值设为 0.40 m。当前目标的地图位置误差进入此范围且反馈剩余路径不超过 0.60 m 时，客户端请求取消该导航目标。只有取消响应包含同一目标 ID 且收到 CANCELED 终态，才把本次主动交接视为成功。导航正常成功也可继续。外部取消和导航失败均不能触发对准。

在 `skills/manipulation.py` 注册 ApproachObject，按标量传递 target_yaw（名义停车点的地图航向，弧度，仅用于限定局部修正范围，实际朝向由机器人到物体的方向决定），物体坐标与后续抓取一致。仅在紧接 ApproachObject 的导航节点启用提前交接。对准超时或超出局部修正范围返回 7 ALIGNMENT_FAILED，顺序树停止，不执行抓放。
