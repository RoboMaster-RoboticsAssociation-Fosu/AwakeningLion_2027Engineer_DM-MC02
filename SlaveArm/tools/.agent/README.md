# SlaveArm 电脑端联调工具

## 工作要求与经验

- [CoRig 左臂电机与夹爪测试](../corig_left_arm_v1/README.md)记录独立电机、夹爪和正式 USB 契约的联调入口。[CoRig 重补调试](../corig_gravity_tuning/README.md)记录 ROS 适配、实机规划、采样和参数导出入口。
- 重补拟合和验证数据在上位机侧处理。验收采样时沿用现有操作入口，准备姿态停稳后，由「开始自动采样」显式启动。规划误差和执行误差分别记录。
- 串口调试入口见 [COMTool](../comtool/README.md)和 [COMTool-x](../comtoolx/README.md)。泰山派服务和部署归 [Pi 分区](../../Pi/.agent/README.md)。

## 当前工作

无。
