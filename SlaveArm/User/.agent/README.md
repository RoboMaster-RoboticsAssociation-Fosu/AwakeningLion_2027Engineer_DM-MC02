# SlaveArm H7 固件

## 工作要求与经验

- 正式构建入口为 [Keil 工程](../../MDK-ARM/CtrlBoard-H7_IMU.uvprojx)和 [EIDE 配置](../../.eide/eide.yml)。
- [遥控操作表](../APP/input_task.c#L5)随输入实现维护。手扶用现有位置环跟随。拨 `SW2` 到下位会失能并退出，重新使能从实测角恢复保持，旧动作等待新的触发。普通本地姿态斜坡窄于 `motion_limit` 安全上限。
- 夹爪 HOME 独立触发，沿用接触判定和自身限速。完成判据包含 Roll3 回平并停稳。CH1 开度控制依赖夹爪标定。2026-12-01 遥控 HOME 实机复验观察到寻零、Roll3 回平及 `DONE`，结果已由用户确认。
- 夹爪闭合基准与联动运行状态分别维护。失能、反馈中断和独立调试运动停止联动并保留有效基准。手扶 HOLD 或普通位置保持在反馈可靠时从两轴实测角恢复当前开度。用户重新寻零时，确认闭合接触才更新基准。H7 重启或下发两轴内部标零后须重新归零。
- 重补在上位机拟合参数，H7 用固定拟合结果与实测关节角计算力矩。各轴兜底上限由同一模型推导，重补启用条件与夹爪开度标定解耦。评估重补时对照同姿态的闭环与重补分项，留出独立姿态验证。
- 从固件仓库根运行 `python SlaveArm/tests/run_arm_debug_tests.py` 核对控制路径，夹爪状态机用 `python SlaveArm/tests/run_gripper_tests.py`，遥控计时用 `python SlaveArm/tests/run_rc_time_tests.py`。
- ArmTask 的优先级和栈由 [CubeMX 工程](../../CtrlBoard-H7_IMU.ioc)维护，任务入口在 [FreeRTOS 保留区](../../Core/Src/freertos.c)。改动后在隔离目录重生成，检查任务只创建一次、保留业务入口，再从 Keil 链接报告核对 `StartArmTask` 的最深调用链及浮点上下文余量。

### Task 与 System 的关系

- [FreeRTOS 入口](../../Core/Src/freertos.c)启动 `InputTask`、`ArmTask`、`ServiceTask`。Task 负责调度时机、调用顺序和状态交接。System 封装具体子系统的状态和处理接口，由所属 Task 调用 `Process` 或 `Step`。
- [InputTask](../APP/input_task.c) 调度 `RcSystem` 和 `BoardLinkSystem`，统一判断遥控许可，从选定输入 System 取出命令，再用 `ArmTask_Notify()` 提交 `ArmTaskCommand_t`。
- [ServiceTask](../APP/service_task.c) 调度 `LedSystem`、`DebugLinkSystem` 和 `ArmUsbSystem`。USB 和 DebugLink 的接收处理与命令取用分属服务和输入路径，跨 Task 通过各自的接口交接。
- [ArmTask](../APP/arm_task.c) 持有运动控制状态，负责反馈检查、控制计算和电机下发。USB 和 DebugLink 用 `ArmTask_ReadSnapshot()` 读反馈；新增输入沿用统一命令接口。

## 当前工作

- 复验夹爪 CH1 操作时的 H7 反馈中断。旧构建的 ArmTask 栈为 2048 字节，Keil 报告夹爪调用链的静态最大深度为 2032 字节。CubeMX 已配置 4096 字节，Keil 和 EIDE 均通过构建。Pi 仍在运行，已观察到 H7 USB 重新枚举。待用新版固件核对拨杆过程的 USB 反馈与实际开度，故障现场尚无 H7 异常寄存器证据。

## 本轮验收

- 2026-12-01，用户确认此前的重补和夹爪联动工作完成验收，随后另报 CH1 操作时反馈中断。重补模型纳入 Pitch 大角度、Roll 和历史小角度数据。H7 和夹爪控制主机回归通过，Keil、EIDE 构建通过。
