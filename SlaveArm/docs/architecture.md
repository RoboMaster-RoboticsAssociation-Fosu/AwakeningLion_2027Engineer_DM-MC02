# 从臂工程

本目录是独立的 SlaveArm 固件工程，直接编译自己的任务和驱动，不再通过板型宏切换。
打开 `MDK-ARM/CtrlBoard-H7_IMU.uvprojx` 使用 ARM Compiler 6；EIDE 配置在 `.eide/eide.yml`。
本工程业务源码、硬件配置和构建输出位于本目录；通用库通过相对路径引用 ../Shared，不引用另一板的业务代码。

## 当前控制链

UART5 DBUS → RcSystem → InputTask → ArmTask → CAN1/CAN2 达妙、CAN3 RS05。

固定任务：InputTask、ArmTask、ServiceTask。InputTask 周期 1 ms，ServiceTask 周期 10 ms。
从臂使用六台达妙、两台 RS05 的 MIT 控制，支持 Keil/DebugLink 目标和增益调试及电机故障灯。
装配调试阶段各轴独立确认使能、发送和报错，单轴未接入或异常不再阻断其他轴。
DebugLink 请求由 ServiceTask 排队，ArmTask 应用；遥控使能及掉线目标冻结仍由输入许可快照决定。

遥控离线检查在同一临界区内取时并读取接收状态，使用该时刻继续处理就绪宽限期。避免 DMA 中断更新下一毫秒的有效帧后，被周期开始的旧时间误判为超时；原 200 ms 离线阈值保持不变。
运行 `python SlaveArm/tests/run_rc_time_tests.py` 可验证真实离线检查函数的下一毫秒中断、上电 0→1 ms、200/201 ms 边界、未收首帧及 uint32 计时回绕。主机只替换时钟与临界区边界；UART/DMA 启动由完整固件构建验证，实际接收仍需上板验证。

## 板间通信

USART10 使用现有循环 DMA 和流帧协议。发送完整遥控快照，接收底盘姿态快照；INS 仅是接收数据，不创建本地采样任务。
遥控负载仍为 44 字节，姿态负载仍为 149 字节，字段、小端编码、CRC 和 5 ms 发送周期保持一致。
`ins_types.h` 只定义完整姿态快照，避免接收端依赖本地 IMU 驱动。
帧格式、负载编解码和数据定义统一在 Shared/Protocol/BoardLink 维护；两端只保留自己的收发职责。

## 保留的行为

上电锁定、SW2 解锁/锁定及遥控失联冻结目标保持原有语义；电机失能/反馈故障按轴处理。
底盘板间超时和重连策略尚未加入，本次拆分不改变这些语义。
UART7 新增 DMA2 Stream0 循环接收，其余现有串口、GPIO、时钟和三路 CAN 初始化保持原配置。
控制任务和入口位于 CubeMX USER CODE 保留区；重生成后由本地入口执行 Shared 中的共用工程修复脚本，保留 AC6 端口和共享源码引用。
UART7 通过 `debug_link_system.c` 上传带名称的反馈/实际下发目标，接收 JSON 单变量设置请求。
接收使用循环 DMA 的 IDLE/半满/全满事件，ServiceTask 解析完整行；错误后按 LF 重新同步。
观测视图宏只选择上传内容，不切换臂/底盘固件。COMTool 面板和连接方法见 `../tools/comtool/README.md`。

## 公共库与保留源码

公共算法、设备驱动、协议、DWT、HAL/CMSIS、FreeRTOS 和 USB 库统一在 ../Shared 维护。
之前移除的通用库已从源码备份恢复，当前没有使用的库保留源码但不加入编译。
机械臂专用算法恢复在 SlaveArm/User/Algorithm/Arm，腿部 VMC 恢复在 Chassis/User/Algorithm/VMC。
板间收发、输入许可、控制任务和硬件回调仍由本工程直接实现，没有臂/底盘切换宏。
MasterArm 当前仅保留目录说明，尚无可编译业务工程。共享目录职责和维护方式见 ../Shared/README.md。
