# WBC 关节顺序

WBC 核心使用统一顺序：FR、FL、RR、RL，每条腿依次为 hip、thigh、calf；后接 PiPER joint1–joint6。名称定义见 `interfaces/include/go2_piper/joint_order.hpp`。

该顺序与选定训练快照记录的策略动作关节名一致。Isaac Sim USD 实际关节顺序、零位、方向、IMU 与策略观测之间的关系尚未验证；后续适配应按关节名称建立显式映射，完成逐关节方向及观测/动作对照后再执行策略。

已有离线参考数据来自旧部署轨迹。它只用于保证核心计算在重构中不发生意外变化，不证明 Isaac Sim 的动力学或闭环运动已对齐。
