# ROS 2 工作空间目录

```text
LeggedManip_Deploy/
├── controller/        WBC C++ 核心、ONNX 推理和模式切换
├── interfaces/        C++ 内部状态、命令类型与关节顺序
├── src/               ROS 2 接口、技能、WBC、Isaac 适配及手柄节点
├── teleop/            通用手柄解码、映射
├── simulator/         同一 Stage 的 Isaac 仿真、相机 ROS 发布与 YAML 配置
├── policies/          策略 ONNX、部署参数
├── config/            手柄映射配置
├── scripts/           构建、启动、验证及依赖安装脚本
├── cmake/             ONNX Runtime 版本和校验值清单
├── tests/             ROS 和 Isaac 仿真验证
├── docs/              接口及使用说明
├── third_party/       本机下载、安装的第三方依赖；不提交 Git
├── build/             各功能包的中间构建产物
├── install/           ROS 2 安装产物及 setup.bash
├── log/               colcon 构建和测试日志
├── logs/              仿真及运行日志；不提交 Git
├── f1-1205_locomotion_scene/     本机扫描场景资产；不提交 Git
└── f1-1205_locomotion_scene.zip  原始场景压缩包；不提交 Git
```

- `cmake/` 目前存放依赖锁定文件，`scripts/install_dependencies.sh` 直接读取。若要移除，须先迁移锁定信息并修改脚本，不能直接删除。
- `third_party/` 的 `installed/ort` 被构建及 ROS 节点使用，运行时仍需要对应 ONNX Runtime 动态库。下载缓存可按需清理，但删除安装目录会使当前构建或运行失败；重新执行安装脚本可恢复。目录中历史遗留的其他第三方库需要逐项确认后再删除。
- `interfaces/` 的 `types.hpp` 和 `joint_order.hpp` 是 C++ 核心和 ROS 适配器共用的内部契约，与 `src` 内对外 ROS 消息不同；当前不能直接删除。未来可以合并到专门的公共核心包，但要一起修改 CMake 和头文件引用。
- `build/`、`install/`、`log/` 和 `logs/` 均可清理并重新生成；清理 build 后需重新构建。场景压缩包如已有完整解压备份可自行决定是否保留，解压后的场景当前是仿真运行输入。`policies/` 的模型和配置是运行输入，应保留。
