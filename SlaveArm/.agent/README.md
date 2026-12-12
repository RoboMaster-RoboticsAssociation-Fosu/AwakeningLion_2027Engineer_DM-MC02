# SlaveArm 从臂工程

## 工作要求与经验

- [从臂工程说明](../docs/architecture.md)记录 H7 的控制链和构建入口。[USB 通信说明](../docs/usb_communication.md)记录从臂与上位机的通信边界。
- 涉及 H7 与 CoRig、Pi 或 ROS 的改动时，按主责子分区登记，注明实际使用的输入来源、桥接服务和固件版本。
- [从臂联调和重补计划](../docs/left_arm_corig_control_and_gravity_plan.md)是对应工作的既有记录入口。接续时用当前源码和实测核对其中的阶段状态。

## 子分区

- [H7 固件、Keil／EIDE 构建与 GCC／Clang 回归](../User/.agent/README.md)
- [Pi 桥接、Windows 接入、部署与回退](../Pi/.agent/README.md)
- [CoRig 打包校验、单臂 ROS 与阻抗仿真](../tools/.agent/README.md)
- [实测数据归档与动力学复算](../data/.agent/README.md)

## 当前工作

右臂现用[上位机控制工程](../tools/corig_cartesian_impedance/README.md)、泰山派常驻 ROS、[独立 USB 桥](../Pi/arm_bridge/README.md)和 H7 位置闭环。[Pi 分区](../Pi/.agent/README.md#当前工作)记录已切换版本和待验动作。旧有线阻抗对照单独保留，H7 由操作者烧录。

门槛与恢复规则见项目根 `AGENTS.md`「全工程门槛的创建与恢复」。离线版已覆盖过期力矩丢弃、观测端断连、连续腕角、采样续收和会话重新接管。CoRig 工程在隔离实例逐一打开。台架验收项见 [Pi 工程说明](../Pi/README.md#部署和台架验收)。

历史力矩模式的接触附加量和位置模式的本地 PID 按 [USB 协议修订号](../docs/usb_communication.md#上位机控制模式附加力矩)区分。
