# Go2 + PiPER｜QiNav 仿真导航启动指南

## 管控平台启动（默认）

在本机使用 ROS 域 0 和本机通信。QiNav 从 `~/.qi_nav_env.sh` 读取 `ROBOT_TYPE=unitree_go2`、`MANAGE_LIVOX_DRIVER=false`、`ROS_DOMAIN_ID=0`、`ROS_LOCALHOST_ONLY=1`。首次配置或修改后台环境后，在没有活动任务时运行 `./scripts/configure_platform_sim.sh`。它为 mqtt-adapter 和 pcl-relay 安装 systemd 覆盖配置，重启两者和 qi-nav-server、qi-mqtt-gateway。日常无需重复执行。

1. 在仓库根目录执行 `./scripts/run_isaac.sh --headless`。等待 `ISAAC_READY`，保持静止。
2. 由平台选择地图并启动定位和导航。先确认平台已加载相应地图，平台地图目录与手动建图的 `maps/2d` 独立。不要再手动启动下文终端 B、C。
3. 可选打开 RViz2，按下文终端 D 操作。定位成功后按 LB + Y 进入 WBC。
4. 下发 GoToGoal 前用 `ros2 topic info /cmd_vel -v` 确认发布者为导航速度平滑器、订阅者含 `wbc_command_coordinator`，并检查其他订阅者是否连接硬件。仅在仿真环境中使用。平台下发目标后用 `ros2 topic echo /cmd_vel` 观察指令。

速度话题由 `simulator/config/isaac.yaml` 的 `navigation.cmd_vel_topic` 控制，修改后重启仿真。若更改该值，导航输出也须匹配。

## 手动启动（独立排查）

仅在平台未运行定位与导航栈时使用。已有地图时，从启动仿真到下发导航目标共用 4 个终端。首次建图见 [建图与重定位](QiNav建图与重定位.md)。

| 终端 | 运行内容 | 继续条件 |
| --- | --- | --- |
| A | Isaac Sim、传感器与 WBC | 出现 `ISAAC_READY`，机器人保持静止 |
| B | QiNav 定位 | 里程计开始更新 |
| C | Nav2 与地图服务 | 地图加载，导航节点激活 |
| D | RViz2 与命令行检查 | 定位成功后下发目标 |

> 如果已完成手动重定位，保留仿真、定位和 RViz2，仅关闭单独启动的 `map_server`，再执行终端 C。无需重复初始化定位。

## 1. 启动仿真 · 终端 A

确认 `simulator/config/isaac.yaml` 中 `navigation.enabled` 为 `true`，场景与地图一致。

```bash
cd /home/ub/wbc/LeggedManip_Deploy
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
./scripts/run_isaac.sh --headless
```

## 2. 加载环境 · 终端 B、C、D 各执行一次

```bash
cd /home/ub/wbc/LeggedManip_Deploy
source scripts/setup_sim_env.sh
```

核对输出中的 `ROS_DOMAIN_ID=0`、`ROS_LOCALHOST_ONLY=1` 和 `MANAGE_LIVOX_DRIVER=false`。地图目录为 `maps/2d/`。更换地图时，B 和 C 使用同一批保存的 PCD 与 YAML 文件。

## 3. 启动定位 · 终端 B

```bash
ros2 launch nav2d_core localization_stack.launch.py \
  robot_type:=unitree_go2 \
  map_pcd:="$MAPS_DIR/f1_1205.pcd" \
  use_sim_time:=false
```

定位栈已包含静态 TF 和 Super LIO。无需另启 `lidar.launch.py` 或建图程序。可在终端 D 检查里程计。

```bash
ros2 topic echo /ql/nav/odometry --once --field pose.pose
```

## 4. 启动导航 · 终端 C

```bash
ros2 launch nav2d_core nav_robot.launch.py \
  robot_type:=unitree_go2 \
  map:="$MAPS_DIR/f1_1205.yaml" \
  use_sim_time:=false \
  cmd_vel_topic:=/cmd_vel \
  max_speed:=0.3
```

此命令启动地图服务，并将速度指令直接发送给 WBC 指令协调节点。保留终端 B，避免再启动包含定位的 `navigation_stack.launch.py`。

## 5. 初始化定位与导航 · 终端 D

```bash
rviz2 -d simulator/config/rviz/f1_1205.rviz &
ros2 topic echo /localize/status
```

1. 将 RViz2 的 **Fixed Frame** 设为 `map`，确认底图、实时点云和洋红色机器人轮廓可见。
2. 用 **2D Pose Estimate** 在地图上按住机器人当前位置，沿机头朝向拖动后松开。
3. 收到 `localization_success` 后，检查实时点云与墙体轮廓是否对齐。按 Ctrl+C 结束状态监听。
4. 按 **LB + Y** 进入 WBC，松开摇杆。用 **Nav2 Goal** 在前方 1～2 米空旷区域拖出目标朝向，松开后观察规划路径、移动与到点停车。

重启定位节点或丢失定位后，重新给出初始位姿。仅重启 RViz2 或导航节点时，只要定位仍然有效，就可以直接下发目标。

## 6. RViz2 显示预设

仓库预设使用俯视视图 **TopDownOrtho**，背景 RGB 设为 `30, 35, 43`，关闭 Grid。先添加底图，再叠加代价地图、点云和路径。下表为推荐显示值。

| 显示类型 | Topic | 颜色 | Alpha | 其他设置 |
| --- | --- | --- | --- | --- |
| Map · 底图 | `/map` | Color Scheme = map | 0.85 | Draw Behind 开启 |
| Map · 全局代价 | `/global_costmap/costmap` | Color Scheme = costmap | 0.25 | Draw Behind 关闭 |
| Map · 局部代价 | `/local_costmap/costmap` | Color Scheme = costmap | 0.55 | Draw Behind 关闭 |
| PointCloud2 · 实时点云 | `/cloud_registered` | FlatColor，深青色 `0, 135, 150` | 0.90 | Points，Size (Pixels) = 2，Decay Time = 0 |
| Path · 全局路径 | `/ql/nav/global_path` | 亮绿 `35, 210, 80` | 1.0 | Billboards，Line Width = 0.06 m |

- **三个 Map** 的 Topic 均建议设为 Reliable、Transient Local、Keep Last、Depth 1。若无数据，先用 `ros2 topic info -v <话题名>` 核对发布端。若发布端为 Volatile，显示端也改为 Volatile。
- **PointCloud2** 选择 Best Effort、Volatile，Position Transformer 选 XYZ，Color Transformer 选 FlatColor。需要看高度时切到 AxisColor，Axis 选 Z。
- **图层取舍** 两张代价地图共用 RViz2 内置色表。日常行走保留局部代价地图，检查绕行路线时再开启全局代价地图。核对定位时暂时关闭两张代价地图。
- **保存布局** 如需个人布局，用 File → Save Config As 另存到用户目录。

## 7. F1-1205 通道复测

以无头模式为基准。仿真雷达相对机身根的位置为 [0.10, 0, 0.34] m，下俯 19°。WBC 静立时机身离地约 0.26 m，对应 QiNav 地面坐标系中约 0.60 m 的安装高度。出生高度 0.35 m 只用于初始化。行走时雷达随身体运动。雷达以 Reliable 发布，IMU 保持 Best Effort。

1. 手动定位后按 LB + Y，在通道另一端选目标。观察绿色路径、洋红色局部轮廓和两侧代价区域，确认能通过、到点停车。
2. 需要检查障碍物时启用橙色 PointCloud2 图层 `ql/nav/cloud_blocking`。该图层使用 Best Effort。开阔区域的局部代价可能全为零。
3. 出现 No map received 时先检查 `ros2 topic hz /local_costmap/costmap`。若有数据且切到 odom 后可见，检查 `ros2 run tf2_ros tf2_echo map odom` 和 `log/runtime/isaac/navigation.log` 的 lag_ms。有头渲染可能使仿真时间累积落后。切回 map 并以无头模式重新验证。
4. 定期更新路径本身不表示失败。若停车，先检查 `ros2 topic echo /navigate_to_pose/_action/status --once --qos-durability transient_local` 的对应目标。状态 4 表示成功，5 表示取消，6 表示中止。中止后检查控制器碰撞告警和目标占用判定，排除障碍后重新下发目标。

本机手动复测已通过该通道。此次仅调整安装高度，未改变障碍物过滤和导航参数。

## 8. 快速检查与退出

在终端 D 按需执行。持续输出的命令用 Ctrl+C 结束。

```bash
# 四个节点均应为 active
for node in map_server planner_server controller_server bt_navigator; do
  ros2 lifecycle get "/$node"
done

# 查看地图坐标下的机身位姿
ros2 run tf2_ros tf2_echo map base_link

# 检查导航发布者、协调节点订阅者和实际速度
ros2 topic info /cmd_vel -v
ros2 topic echo /cmd_vel
```

手柄接管不会取消导航目标。需要结束导航时，先在 RViz2 的 Navigation ² 面板取消当前目标，确认机器人停稳，再按 **LB + A** 返回 Hold。依次关闭导航、定位、RViz2 和仿真。
