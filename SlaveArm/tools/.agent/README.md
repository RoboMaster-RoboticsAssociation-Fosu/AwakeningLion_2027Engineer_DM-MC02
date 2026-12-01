# SlaveArm 电脑端联调工具

## 工作要求与经验

- [CoRig 左臂电机与夹爪测试](../corig_left_arm_v1/README.md)记录独立电机、夹爪和正式 USB 契约的联调入口。[CoRig 重补调试](../corig_gravity_tuning/README.md)记录 ROS 适配、实机规划、采样和参数导出入口。
- [Roll 轴重补调试](../corig_roll_gravity_tuning/README.md)用于重点补采 Roll 轴，沿用准备姿态、显式启动和停稳拟合流程。双向接近行程以实际准备角的整条碰撞检查结果为准。
- [Pitch 轴重补调试](../corig_pitch_gravity_tuning/README.md)补采 Pitch1、Pitch2 正向和 Pitch3 双向大角度。Pitch1 扫角前先展开 Pitch2，准备和执行规划均检查台架地面。台架布置改变时重新核对地面高度。
- [从臂重补观测工程](../corig_torque_observer/arm_torque_observer.crpj)用于切换和比较闭环加重补、仅闭环、仅重补。读取 H7 回报的实际模式。达妙轴的闭环及总力矩由已下发参数和反馈估算。
- 重补拟合和验证数据在上位机侧处理。准备姿态停稳后由「开始自动采样」显式启动。记录双向各自的实测角和力矩，保留原始停稳样本和留出姿态。补采大角度时同时回放小角度数据，核对更新对已覆盖姿态的影响。
- 串口调试入口见 [COMTool](../comtool/README.md)和 [COMTool-x](../comtoolx/README.md)。泰山派服务和部署归 [Pi 分区](../../Pi/.agent/README.md)。

## 当前工作

无。

## 本轮验收

- 2026-12-01，Roll 专项采集 8 对停稳样本，Pitch 专项采集 12 对，其中 4 对用于留出复算。用户确认本轮验收完成。
