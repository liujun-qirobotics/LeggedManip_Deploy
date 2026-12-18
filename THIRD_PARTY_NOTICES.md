# 第三方依赖来源

- ONNX Runtime 1.23.2：<https://github.com/microsoft/onnxruntime>，MIT，使用官方 CPU C++ 发布包；具体版本、下载地址及哈希在 `scripts/Dependencies.lock`。发布包中其他组件须依照其附带说明处理。
- yaml-cpp：<https://github.com/jbeder/yaml-cpp>，MIT，使用系统开发包。
- OpenSSL：<https://www.openssl.org/>，使用系统开发包，具体许可依据安装版本。

第三方下载和安装产物放在 `third_party/`，构建产物放在 `build/`。Isaac Sim、ROS 2 和训练侧模型的接入与依赖说明将在实际实现阶段补充。
