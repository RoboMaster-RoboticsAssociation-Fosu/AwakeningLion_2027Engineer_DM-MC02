# SlaveArm H7 固件

## 工作要求与经验

- 正式构建入口为 [Keil 工程](../../MDK-ARM/CtrlBoard-H7_IMU.uvprojx)和 [EIDE 配置](../../.eide/eide.yml)。
- [遥控操作表](../APP/input_task.c#L5)随输入实现维护。手扶用现有位置环跟随。拨 `SW2` 到下位会失能并退出，重新使能从实测角恢复保持，旧动作等待新的触发。普通本地姿态斜坡窄于 `motion_limit` 安全上限。
- 夹爪 HOME 独立触发，沿用接触判定和自身限速。完成判据包含 Roll3 回平并停稳。CH1 开度控制依赖夹爪标定。2026-12-01 遥控 HOME 实机复验观察到寻零、Roll3 回平及 `DONE`，结果已由用户确认。
- 夹爪闭合基准与联动运行状态分别维护。失能、反馈中断和独立调试运动停止联动并保留有效基准。手扶 HOLD 或普通位置保持在反馈可靠时从两轴实测角恢复当前开度。用户重新寻零时，确认闭合接触才更新基准。H7 重启或下发两轴内部标零后须重新归零。
- 重补在上位机拟合参数，H7 用固定拟合结果与实测关节角计算力矩。各轴兜底上限由同一模型推导，重补启用条件与夹爪开度标定解耦。评估重补时对照同姿态的闭环与重补分项，留出独立姿态验证。
- [动力学补偿算法](../Algorithm/Arm/arm_dynamics_compensation.c)集中维护实测重力、七轴摩擦以及 Pitch1、Roll1、Pitch2 的局部等效惯量。[ArmTask](../APP/arm_task.c)在定时轨迹中使用参考速度；本地姿态、手扶和保持使用实测运动计算受限助力。验证时分别记录所选分项、H7 回执及运动中的实际反馈。
- 从固件仓库根运行 `python SlaveArm/tests/run_arm_debug_tests.py` 核对控制路径，夹爪状态机用 `python SlaveArm/tests/run_gripper_tests.py`，遥控计时用 `python SlaveArm/tests/run_rc_time_tests.py`。
- ArmTask 的优先级和栈由 [CubeMX 工程](../../CtrlBoard-H7_IMU.ioc)维护，任务入口在 [FreeRTOS 保留区](../../Core/Src/freertos.c)。改动后在隔离目录重生成，检查任务只创建一次、保留业务入口，再从 Keil 链接报告核对 `StartArmTask` 的最深调用链及浮点上下文余量。

### Windows 构建与主机回归

从固件仓库根 `code_framework v1.1` 运行回归。Windows 已验证的 Python 为 `D:\Software\DevTools\Python\python.exe`。用 `Get-Command gcc,clang` 核对 PATH，GCC 来自 VSming 的 MinGW-w64，Clang 来自 LLVM。测试脚本负责给 Clang 配置 MinGW 目标和头文件。正式 USB 和调试链路分别用 `python SlaveArm/tests/run_usb_tests.py`、`python SlaveArm/tests/run_debug_link_system_tests.py`。控制、夹爪和遥控用上文对应的脚本。

目标构建从 `SlaveArm` 目录执行。Keil 的 `UV4.exe` 是图形程序，在 PowerShell 等待进程退出后读本次日志，核对目标、错误／警告数及产物。HEX 在 `MDK-ARM\CtrlBoard-H7_IMU\CtrlBoard-H7_IMU.hex`。

```powershell
$keil = 'D:\Software\DevTools\Keil\UV4\UV4.exe'
$log = Join-Path $PWD 'build\keil-cli.log'
$build = Start-Process $keil -WorkingDirectory $PWD.Path -ArgumentList "-b MDK-ARM\CtrlBoard-H7_IMU.uvprojx -t CtrlBoard-H7_IMU -o `"$log`"" -Wait -PassThru
Get-Content $log -Tail 10
if ($build.ExitCode -ne 0) { throw "Keil exit $($build.ExitCode)" }
```

EIDE 的现用构建器在 `E:\AppDataRoots\VSCodeExtensions\cl.eide-3.27.2\res\tools\win32\unify_builder\unify_builder.exe`。从同一目录使用 EIDE 为当前目标生成的 `build\CtrlBoard-H7_IMU\builder.params`，核对 `target=CtrlBoard-H7_IMU` 和 `toolchain=AC6`。这台机器安装了 .NET 8，以下调用仅在构建子进程设置运行时兼容选项。扩展换版后按实际扩展位置更新路径。成功生成的 HEX 为 `build\CtrlBoard-H7_IMU\SlaveArm.hex`，烧录由用户操作。

```powershell
cmd.exe /d /c 'set "DOTNET_ROLL_FORWARD=Major" && "E:\AppDataRoots\VSCodeExtensions\cl.eide-3.27.2\res\tools\win32\unify_builder\unify_builder.exe" -p "build\CtrlBoard-H7_IMU\builder.params"'
if ($LASTEXITCODE -ne 0) { throw "EIDE exit $LASTEXITCODE" }
```

### Task 与 System 的关系

- [FreeRTOS 入口](../../Core/Src/freertos.c)启动 `InputTask`、`ArmTask`、`UsbTask`、`ServiceTask`。Task 负责调度时机、调用顺序和状态交接。System 封装具体子系统的状态和处理接口，由所属 Task 调用 `Process` 或 `Step`。
- [InputTask](../APP/input_task.c) 调度 `RcSystem` 和 `BoardLinkSystem`，统一判断遥控许可，从选定输入 System 取出命令，再用 `ArmTask_Notify()` 提交 `ArmTaskCommand_t`。
- [ServiceTask](../APP/service_task.c) 调度 `LedSystem` 和 `DebugLinkSystem`。
- [UsbTask](../APP/usb_task.c) 直接负责 USB 收发队列、会话、协议处理和反馈发布。CubeMX 创建 `AboveNormal`、2 KiB 栈的线程，`StartUsbTask()` 初始化 USB_DEVICE 后调用 `UsbTask_Run()`。CDC 回调通知该任务，InputTask 通过 `UsbTask_TakeArmCommand()` 接收命令。重生成后核对线程创建、USB 初始化和业务入口各执行一次。
- [ArmTask](../APP/arm_task.c) 持有运动控制状态，负责反馈检查、控制计算和电机下发。USB 和 DebugLink 用 `ArmTask_ReadSnapshot()` 读反馈；新增输入沿用统一命令接口。

- 末端阻抗模式用 SW2 中、SW1 上、IW 任意边沿选择。派端 ROS 处理规划，C++ 控制器从 H7 快速反馈计算七轴关节侧力矩。H7 检查会话、许可和源反馈时效，再执行力矩并本地控制夹爪开度及腕爪力矩分配。报文与时基见[有线阻抗协议](../../docs/usb_communication.md#泰山派有线阻抗反馈)，实机限幅见[对照工程](../../tools/corig_cartesian_impedance/README.md)。

- H7 本地承重保持使用实测重补和 CMSIS-DSP 单精度成对正余弦。Keil 和 EIDE 对动力学补偿文件使用 `-O2`，有效性判断保留 IEEE 浮点语义。板上按 1 ms 调度，Keil Watch 的 `g_arm_tcp_timing` 记录每次工作的周期数、最大工作耗时、最大相邻起始间隔和调度错过次数。周期数乘一百万再除以运行时 `SystemCoreClock` 得到微秒。台架检查须让 samples 持续增长，并同时查看 max_cycles、max_period_cycles 和 deadline_misses。

- 上位机位置控制按[动作 13 修订号 2](../../docs/usb_communication.md#上位机控制模式附加力矩)核对本地 PID 和夹爪开度。旧阻抗力矩模式的验收单独记录。

## 当前工作

- CubeMX `usbTask` 与独立 Pi 桥已通过离线回归。此次固件的烧录、八电机 CAN 下发与停流保持等待同批台架验收，由 [Pi 分区](../../Pi/.agent/README.md#当前工作)记录配套版本和结果。

- 2026-12-03 新重补已完成主机构建与 ROS 回放，覆盖低肩角、大肩角、两侧 Roll1 及两种腕姿的 Roll2，用户反馈 Roll2 两侧仍无法保持。新一轮已修复负腕姿在四个留出点的重补方向，保留原 Pitch1 局部项；用户随后确认整体效果明显改善。正、负腕姿的松手保持结果仍待逐项记录。[实测数据与评估](../../data/analysis/report.md)

- 本地动作和手推助力已接入当前源码。用户自行烧录 H7，本地运动与手推两种工况的助力效果仍待真机核验；验证时关注起停和接近限位时的分项力矩。

- 遥控失联保持已完成固件修改和离线验证，待台架复验。复验时同步检查来源及重新使能状态、电机使能、Pitch1 重补和实际姿态，区分遥控超时、接收机实际下位与电机供电中断。

## 本轮验收

- 2026-12-02，用户确认夹爪 CH1 反馈中断和关节基础控制两项已处理完毕。遥控失联保持已在正式 USB 和 DebugLink 输入下通过 GCC、Clang 主机回归，覆盖运动中断、换源、重连和真实下拨。Keil、EIDE 构建通过，未烧录本次修改。

- 2026-12-01，用户确认此前的重补和夹爪联动工作完成验收，随后另报 CH1 操作时反馈中断。重补模型纳入 Pitch 大角度、Roll 和历史小角度数据。H7 和夹爪控制主机回归通过，Keil、EIDE 构建通过。
