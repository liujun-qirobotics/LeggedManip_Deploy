# 第三方依赖来源

项目不复制下述源码到版本管理目录；官方源码克隆到忽略的 `third_party/`，安装产物放在 `third_party/installed/`，编译中间产物放在 `build/`。精确版本及哈希见 `cmake/Dependencies.lock`。发布二进制或再分发前，须按各依赖许可证附带相应文本及第三方声明。

- Unitree SDK2 2.0.2：<https://github.com/unitreerobotics/unitree_sdk2>，BSD 3-Clause，具体许可文件为其源码的 `LICENSE`。安装上游预编译 SDK 及其内置 DDS 依赖，未修改其源文件。
- Eclipse Cyclone DDS 0.10.2：<https://github.com/eclipse-cyclonedds/cyclonedds>，EPL-2.0 或 EDL-1.0，见其 `LICENSE` 和源码文件头；编译生成 IDL 工具，未复制或修改源码。
- ONNX Runtime 1.23.2：<https://github.com/microsoft/onnxruntime>，MIT，见其 `LICENSE`；安装 Microsoft 官方 CPU 发布包，未修改源码。发布包中的第三方组件需另查其随包许可证。
- MuJoCo 3.3.7：本机 SDK `/home/ub/sdk/mujoco-3.3.7`，未随项目分发；参见 <https://github.com/google-deepmind/mujoco> 的 Apache-2.0 许可及其第三方说明。
- Unitree MuJoCo：<https://github.com/unitreerobotics/unitree_mujoco>，BSD 3-Clause。`simulator/robot/go2_piper/scene_unitree.xml` 源于上游 `unitree_robots/go2/scene.xml`，替换了机器人 include；许可见模型目录下的 `LICENSE-Unitree`。
- Go2 + PiPER 任务模型与网格由训练侧 `LeggedManip_Lab/mujoco/robots/go2_piper/` 复制，仓库声明为 Apache-2.0，许可见模型目录下的 `LICENSE-LeggedManip-Lab`。网格具体来源和再分发权利还需按训练仓库资产来源逐项核查。
- 仿真窗口的鼠标相机操作参考并改编自 MuJoCo 3.3.7 `sample/basic.cc`，Copyright 2021 DeepMind Technologies Limited，Apache-2.0。
