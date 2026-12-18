# F1-1205 建图与重定位

## 环境

使用普通 Bash。所有新开的 ROS 2 操作终端先执行以下命令，仿真终端直接按下节启动即可。

```bash
cd /home/ub/wbc/LeggedManip_Deploy
source scripts/setup_sim_env.sh
```

核对输出为 Domain 50、LOCALHOST_ONLY=1、MANAGE_LIVOX_DRIVER=false。脚本沿用已设置的域和本机通信选项，未设置时默认 50 和 1。它只影响当前终端及其后代进程。切换通信域后需重启旧域中的节点。使用其他安装路径时可预设 QINAV_WS 和 LIVOX_INSTALL。

## 建图

如果仿真、静态 TF 和 RViz2 正在同一个隔离域运行，直接从第 3 步开始。

1. 终端 A 在仓库根目录执行 `./scripts/run_isaac.sh --headless`，确保 navigation.enabled 为 true，应用当前建筑场景。
2. 终端 B 加载环境，执行 `ros2 launch cloud_preprocess lidar.launch.py robot_type:=unitree_go2`。此时只需要一份 livox_frame → base_link 静态 TF。
3. 新终端加载环境，保持机器人静止。每次建图使用新的绝对工作目录，避免 Super LIO 使用 QiNav 源码目录中的默认缓存。若路径含空格或 shell 特殊字符，请先换用简单的绝对路径。

```bash
WORK_DIR=$(mktemp -d "$MAPS_DIR/slam_XXXXXXXX") &&
ros2 launch super_lio Livox_mid360.py \
  rviz:=false save_map:=true pub_map:=true octomap:=true \
  map_dir:="$WORK_DIR"
```

4. 另开终端加载环境，确认有里程计和建图数据。命令如持续等待，可用 Ctrl+C 停止查询。

```bash
ros2 topic echo /ql/nav/odometry --once --field pose.pose
ros2 topic echo /cloud_registered --once --field header --qos-reliability best_effort
ros2 topic echo /projected_map --once --field info --qos-durability transient_local
ros2 run tf2_ros tf2_echo odom base_link
```

记录建图起点里程计的位置和朝向，以便从同一位置重定位。RViz2 的 Fixed Frame 切到 odom，添加 TF、PointCloud2 /cloud_registered、PointCloud2 /ql/nav/laser_map、Map /projected_map、Odometry /ql/nav/odometry。点云用 Best Effort，地图用 Reliable 和 Transient Local。先关闭原始点云显示。

5. 确认初始化完成后，按 LB + Y 进入 WBC，低速前进 3～5 米，转向、停稳，检查墙体重影与静止漂移。确认稳定后扩大范围并回到起点。当前静态扫描网格不保证墙体具有物理碰撞。

## 保存

让机器人停稳，保持建图进程运行。另开已加载环境的终端。只有一套建图程序可以使用本机共享的 /tmp/map.pcd，通信域不能隔离这个文件。下面的检查会在发现同名文件时停止，请先核实归属，不要直接删除。

```bash
ros2 service list | grep -E '^/(map_save|save_gridmap)$'
```

确认两个服务都存在后执行。

```bash
if [[ -e /tmp/map.pcd || -L /tmp/map.pcd ]] || compgen -G "$MAPS_DIR/f1_1205.*" >/dev/null; then
  echo "已有临时地图或同名文件，暂停保存"
else
  ros2 run nav_server map_saver_cli --mode 2d f1_1205 &&
  ls -lh "$MAPS_DIR"/f1_1205.{yaml,pgm,pcd,bt,zip}
fi
```

检查各文件非空，再停止 Super LIO、独立静态 TF 和仿真。首次重定位建议从原建图起点重新启动仿真。

## 加载与手动重定位

1. 重新启动无头仿真。定位栈自带静态 TF 和 Super LIO，勿重复启动建图阶段的终端 B 和建图进程。新终端加载环境后运行：

```bash
ros2 launch nav2d_core localization_stack.launch.py \
  robot_type:=unitree_go2 map_pcd:="$MAPS_DIR/f1_1205.pcd" use_sim_time:=false
```

2. 另开终端加载环境，启动二维地图服务供 RViz2 查看。

```bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$MAPS_DIR/f1_1205.yaml" -p use_sim_time:=false
```

3. 再开终端加载环境，激活地图并监听定位结果。

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 topic echo /ql/nav/odometry --once --field pose.pose
ros2 topic echo /localize/status
```

4. RViz2 使用 map 固定坐标系和 /map 栅格地图。在 2D Pose Estimate 中按建图坐标给出机器人所在位置与朝向。不要直接使用 Isaac 世界出生坐标。收到 localization_success 后用 `ros2 run tf2_ros tf2_echo map base_link` 检查连续位姿，再缓慢移动并观察 /cloud_registered 与地图是否对齐。仅加载地图不代表定位已成功。
