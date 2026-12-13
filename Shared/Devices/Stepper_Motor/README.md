# Stepper CAN 命令与系统状态读取

本目录是底盘当前使用的本地 Stepper 实现，包含命令发送、周期查询、五包回复重组和反馈单位转换。它替换原 USART10 步进协议入口，使用 CAN3 的经典 CAN 扩展帧；当前按单个 X 轴电机使用。

## 接口与单位

| 接口 | 作用 |
| --- | --- |
| `Stepper_Motor_Set_Cmd` | 使能或失能，发送 `F3 AB ... 6B` |
| `Stepper_Motor_Set_Speed` | 输出轴角速度 rad/s；换算为电机轴 RPM，限幅至 2100 RPM |
| `Stepper_Motor_Set_Position` | 输出轴累计角度 rad、输出轴速度 rad/s；换算为电机轴脉冲，发送两包绝对位置命令 |
| `Stepper_Motor_Clear_Position` | 请求清当前位置；反馈数值等待电机回复更新 |
| `Stepper_Motor_Call_Info` | 发送 `43 7A 6B` 系统状态查询 |
| `Stepper_RxInfo_Unpack` | 校验并重组完整系统状态后发布反馈 |

地址默认 3，减速比 30。`Set.pulses_per_rev` 为电机轴每转脉冲数；底盘实例默认 3200，必须与驱动板步距角/细分设置一致。

发送扩展 ID 为 `(motor_Addr << 8) | packet`。普通命令使用 packet=0，位置命令使用 packet=0、1。位置命令要求 TX FIFO 至少有两个空槽；无效数值、零脉冲配置和不足空间会返回错误或 BUSY。

## 状态回复

地址 3 的系统状态使用 `0x300`～`0x304`，按 packet=0～4 顺序到达。前四包 8 字节，最后一包 2 字节，每包首字节为 `0x43`；重组数据还校验长度/类型字段、结束字节 `0x6B` 及方向字段。

完整有效回复才更新 `Data`、`last_feedback_time_ms`、`feedback_valid` 和 `feedback_sequence`。后续分包到达时，若距该回复首包已满 20 ms，则丢弃此次重组；新首包重新开始计时和重组。缺包、乱序或无效完整帧不发布新快照；上一完整快照由底盘按时间判断是否过期。

| 字段 | 单位与含义 |
| --- | --- |
| `Data.total_position` | 输出轴累计角度 rad，保留正负方向 |
| `Data.position` | 输出轴单圈角度，范围 `[0, 2π)` |
| `Data.speed` | 输出轴角速度 rad/s，保留方向 |
| `Data.phase_current` | 相电流 mA |
| `Data.motor_status` | 电机状态字节；由使用方解释相关状态位 |

底盘每 20 ms 查询一次，完整反馈按 50 ms 判断时效。读取函数应由 CAN RX 路径串行调用；当前重组缓冲为驱动单例，不提供多个电机交错回复的独立状态。

本模块的主机测试验证实际驱动编码、单位换算与分包处理；真实电机固件版本、参数、总线时序和机械传动仍需实机核对。

在仓库根目录运行 `python Shared/Devices/Stepper_Motor/tests/run_tests.py`，或通过底盘 `run_basic_tests.py` 一并执行。
