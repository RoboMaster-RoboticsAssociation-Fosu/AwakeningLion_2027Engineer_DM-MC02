# SlaveArm 从臂工程

## 工作要求与经验

- [从臂工程说明](../docs/architecture.md)记录 H7 的控制链和构建入口。[USB 通信说明](../docs/usb_communication.md)记录从臂与上位机的通信边界。
- 涉及 H7 与 CoRig、Pi 或 ROS 的改动时，按主责子分区登记，注明实际使用的输入来源、桥接服务和固件版本。构建、主机测试、部署与实机动作分别留证。
- [从臂联调和重补计划](../docs/left_arm_corig_control_and_gravity_plan.md)是对应工作的既有记录入口。接续时用当前源码和实测核对其中的阶段状态。

## 子分区

- [H7 固件](../User/.agent/README.md)
- [Pi 桥接、网页遥控与部署](../Pi/.agent/README.md)
- [CoRig、ROS 适配与电脑端工具](../tools/.agent/README.md)

## 当前工作

无。
