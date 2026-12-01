# SlaveArm H7 固件

## 工作要求与经验

- 正式构建入口为 [Keil 工程](../../MDK-ARM/CtrlBoard-H7_IMU.uvprojx)和 [EIDE 配置](../../.eide/eide.yml)。
- 手扶用现有位置环跟随。拨 `SW2` 到下位会失能并退出，重新使能从实测角恢复保持，旧动作等待新的触发。普通本地姿态斜坡窄于 `motion_limit` 安全上限，夹爪 HOME 有自己的动作和限速。
- 重补在上位机拟合参数，H7 用固定拟合结果与实测关节角计算力矩。台架可用手摆到其他姿态，再观察松手保持。
- 从固件仓库根运行 `python SlaveArm/tests/run_arm_debug_tests.py` 核对控制路径，夹爪状态机用 `python SlaveArm/tests/run_gripper_tests.py`，遥控计时用 `python SlaveArm/tests/run_rc_time_tests.py`。

### Task 与 System 的关系

- [FreeRTOS 入口](../../Core/Src/freertos.c)启动 `InputTask`、`ArmTask`、`ServiceTask`。Task 负责调度时机、调用顺序和状态交接。System 封装具体子系统的状态和处理接口，由所属 Task 调用 `Process` 或 `Step`。
- [InputTask](../APP/input_task.c) 调度 `RcSystem` 和 `BoardLinkSystem`，统一判断遥控许可，从选定输入 System 取出命令，再用 `ArmTask_Notify()` 提交 `ArmTaskCommand_t`。
- [ServiceTask](../APP/service_task.c) 调度 `LedSystem`、`DebugLinkSystem` 和 `ArmUsbSystem`。USB 和 DebugLink 的接收处理与命令取用分属服务和输入路径，跨 Task 通过各自的接口交接。
- [ArmTask](../APP/arm_task.c) 持有运动控制状态，负责反馈检查、控制计算和电机下发。USB 和 DebugLink 用 `ArmTask_ReadSnapshot()` 读反馈；新增输入沿用统一命令接口。

## 当前工作

### Roll3 手扶与夹爪联动实机复验

- 观察起手是否容易带动 Roll3，以及手扭、停止时夹爪开度是否稳定。同步看 Roll3 和夹爪电机的实测角、速度以及实际开度。
- 最近一轮已完成 Keil、EIDE 构建和主机回归。该轮交付时尚未确认新版烧录或实机结果。
