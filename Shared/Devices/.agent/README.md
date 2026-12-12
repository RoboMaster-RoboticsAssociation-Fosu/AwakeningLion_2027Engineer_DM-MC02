# Shared 设备驱动

## 工作要求与经验

- 本分区维护电机、遥控器和传感器驱动。设备报文的编码、反馈解析和设备侧单位换算归驱动，关节传动比、动作目标及调度归使用该驱动的板端工程。
- 修改达妙、RS05 或遥控器驱动时，核对从臂工程的实际引用。可从固件仓库根目录运行 `python SlaveArm/tests/run_arm_debug_tests.py` 验证真实驱动编解码及其控制调用链。涉及从臂遥控接收计时时，另运行 `python SlaveArm/tests/run_rc_time_tests.py`。
- QD4310 的专用入口见 [驱动说明](../QD4310_Motor/README.md) 和 [测试脚本](../QD4310_Motor/tests/run_tests.py)。主机测试验证软件行为，实际 CAN 收发、遥控接收和电机响应由对应板的实机结果确认。

- [从臂轴表](../../../SlaveArm/User/APP/arm_task.c)中 Roll1 使用 DM_J4340_V1_1，Roll2 和 Pitch3 使用 DM_J4310_TMAX_12_5。验证编码与反馈使用同一量程。底盘工程也引用 DM_Motor.c，其构建与实机验证由底盘维护者负责。

## 当前工作

无。
