# 通用手柄输入

`teleop/` 保留 Linux Xbox 兼容 joystick 的只读设备输入、归一化、按钮映射和末端姿态目标辅助计算。参数位于 `config/teleop.yaml`。

这些组件当前只是可复用的输入库和探测工具，尚未接入 ROS 2、Isaac Sim 或 WBC 控制循环。按键与速度设置是原仿真阶段的暂定值，不代表已经在新仿真后端验收。

构建后可以在设备连接且有读取权限时使用：

```bash
./scripts/build_core.sh
./build/core/teleop/gamepad_calibrate /dev/input/js0 config/teleop.yaml 60
```

校准工具只读设备，输出轴与按钮的编号和值，不发送机器人控制命令，也不会自动修改配置。需要逐项观察后人工编辑 YAML。
