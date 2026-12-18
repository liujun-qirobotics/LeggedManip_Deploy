# 通用手柄输入

`src/teleop/legged_teleop/` 保留 Linux Xbox 兼容 joystick 的只读设备输入、归一化、按钮映射和末端姿态目标辅助计算。参数位于 `src/teleop/legged_teleop/config/teleop.yaml`。

`run_isaac.sh` 自动启动 ROS 2 手柄节点，默认读取 `/dev/input/js0`，未连接时每隔两秒重试，可通过 `GAMEPAD_DEVICE` 修改。手柄连接后先松开按键以解锁输入。节点仅在 WBC 模式发布手柄操作，指令协调节点负责同步末端目标并向 WBC 输出；断开或停止操作后协调节点将底盘速度置零。详见 [指令协调节点说明](指令协调节点说明.md)。


## 手柄映射

- `LB + Y`：请求进入 WBC；`LB + A`：WBC 返回 Hold，在 Hold 再按一次请求 Lie；`LB + X`：由 Lie 请求站立。
- WBC 中左摇杆控制前后与横移，右摇杆左右控制转向。
- 按住 `LT`：右摇杆控制末端 x/y，方向键上下控制 z；`LT + RB` 时右摇杆控制末端 pitch/yaw，方向键左右控制 roll。
- 按住 `LT` 后 `X/B` 分别控制夹爪打开/关闭，请求话题 `/wbc/gripper_request` 的值为 `1/-1`。仿真运行时为训练侧 USD 增加两个独立的滑动关节，关节状态发布到 `/wbc/gripper_state`；开合目标、速度及力矩参数在 `simulator/config/isaac.yaml` 中设置。夹爪抓取和物体接触效果仍需在具体任务场景验证。

若需要改变映射，修改 `src/teleop/legged_teleop/config/teleop.yaml`；末端 z 的手柄范围以训练地面为基准，节点自动加上场景的 `ground_height`。模式请求提交不等于切换成功，请查看 `/wbc/status`。
