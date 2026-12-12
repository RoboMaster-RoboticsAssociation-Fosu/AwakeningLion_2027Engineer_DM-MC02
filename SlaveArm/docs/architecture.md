# 从臂工程

本目录是独立的 SlaveArm 固件工程，直接编译自己的任务和驱动，不再通过板型宏切换。
打开 `MDK-ARM/CtrlBoard-H7_IMU.uvprojx` 使用 ARM Compiler 6；EIDE 配置在 `.eide/eide.yml`。
本工程业务源码、硬件配置和构建输出位于本目录；通用库通过相对路径引用 ../Shared，不引用另一板的业务代码。

## 当前控制链

UART5实体DBUS / USB网页DBUS → RcSystem来源选择 → InputTask遥控许可；正式 USB 输入 → InputTask → ArmTask → CAN1（Yaw、Pitch1）/ CAN2（其余四台达妙与两台 RS05）。CAN3 保留外设初始化，但不再承担电机收发。

CubeMX 创建 InputTask、ArmTask、UsbTask 和 ServiceTask。InputTask 周期为 1 ms，ServiceTask 每 10 ms 处理 LED 和 DebugLink。CDC 收发与复位事件直接唤醒 UsbTask。
从臂使用六台达妙、两台 RS05 的 MIT 控制，支持 Keil/DebugLink 目标和增益调试及电机故障灯。
装配调试阶段各轴独立确认使能、发送和报错，单轴未接入或异常不再阻断其他轴。
DebugLink 请求由 ServiceTask 解析并暂存，InputTask 选择输入来源，再通过
`ArmTask_Notify()` 提交统一命令。ArmTask 不包含上位机参数名、调试枚举或调试专用队列。
遥控使能仍由 InputTask 统一决定；正式输入中断由 ArmTask 本地减速停止保持。

`User/APP/input_task.h` 的 `ARM_INPUT_SOURCE` 是唯一输入来源选择点：

- `ARM_INPUT_SOURCE_APPLICATION` 为当前默认值，消费 type=0x20 的正式 USB 目标/动作；保留遥控许可，检查会话、指令新鲜度与动作编号。
- `ARM_INPUT_SOURCE_DEBUG_LINK` 提取 UART7 目标、Kp/Kd 和单次标零请求，以及显式夹爪标定请求；切换后重新编译烧录。
- 旧 type=0x10 的八浮点通信测试帧仍只存储，不接入电机动作。正式链路、夹爪标定和验证边界见 [V1使用说明](../tools/corig_left_arm_v1/README.md)。

目标、Kp、Kd 的更新掩码和 `zero_request_mask` 属于正式的 `ArmTaskCommand_t` 契约，
每位对应一轴。连续提交时同轴同字段取最新值，标零请求合并并只消费一次。
冻结期间丢弃目标更新；Kp/Kd 和标零行为保持原有语义。
DebugLink 与 USB 均通过 `ArmTask_ReadSnapshot()` 读取 `ArmTaskSnapshot_t`，
不直接访问 `g_arm_task` 内部布局。以后调整控制算法时，维持命令及快照契约即可。

遥控离线检查在同一临界区内取时并读取接收状态，使用该时刻继续处理就绪宽限期。避免 DMA 中断更新下一毫秒的有效帧后，被周期开始的旧时间误判为超时；原 200 ms 离线阈值保持不变。
运行 `python SlaveArm/tests/run_rc_time_tests.py` 可验证真实离线检查函数的下一毫秒中断、上电 0→1 ms、200/201 ms 边界、未收首帧及 uint32 计时回绕。主机只替换时钟与临界区边界；UART/DMA 启动由完整固件构建验证，实际接收仍需上板验证。

## 板间通信

USART10 使用现有循环 DMA 和流帧协议。发送完整遥控快照，接收底盘姿态快照；INS 仅是接收数据，不创建本地采样任务。
遥控负载仍为 44 字节，姿态负载仍为 149 字节，字段、小端编码、CRC 和 5 ms 发送周期保持一致。
`ins_types.h` 只定义完整姿态快照，避免接收端依赖本地 IMU 驱动。
帧格式、负载编解码和数据定义统一在 Shared/Protocol/BoardLink 维护；两端只保留自己的收发职责。

## 保留的行为

上电锁定和 SW2 解锁/锁定保持原有语义。DebugLink 直控保留遥控失联冻结；正式 USB 模式取消旧终点并按已配置速度/加速度减速保持。装配调试仍逐轴处理；夹爪耦合模式下，两台 RS05 的反馈/发送故障成对处理。
底盘板间超时和重连策略尚未加入，本次拆分不改变这些语义。
UART7 新增 DMA2 Stream0 循环接收，其余现有串口、GPIO、时钟和三路 CAN 初始化保持原配置。
控制任务和入口位于 CubeMX USER CODE 保留区；重生成后由本地入口执行 Shared 中的共用工程修复脚本，保留 AC6 端口和共享源码引用。
UART7 通过 `debug_link_system.c` 上传带名称的反馈/实际下发目标，接收 JSON 单变量设置请求。
接收使用循环 DMA 的 IDLE/半满/全满事件，ServiceTask 解析完整行；错误后按 LF 重新同步。
观测视图宏只选择上传内容，与输入来源选择独立，不切换臂/底盘固件。
`arm_task.h` 中 `ARM_DEBUG_RAW_MOTOR_VIEW=0/1` 由 H7 编译选择转换后/原始电机反馈；
该开关仅影响UART7。正式USB固定为控制侧坐标的单帧最小反馈；七轴/grip角度均为rad，Opening单列为0～1。
`g_arm_task.control.motion_limit[8]`是H7逐轴速度/加速度配置，字段为speed_rad_s/acceleration_rad_s2；初值沿用用户当前界面的0.4/0.4，USB不再携带或改写。新单轴请求取消其余轴旧终点，沿各自参数制动后保持；CAN周期保持帧继续发送。可调RS05限力矩已从上位机指令移除，仅保留驱动协议范围及固件自动寻零内部配置。
`g_arm_task.control.period_ms[8]`决定逐轴正常运控计算/发帧周期，单位ms，0按1处理；当前用户配置前六轴2ms、末端两轴1ms。任务/反馈检查/状态机仍每1ms运行，失能、使能管理和标零不被节流。USB action=8走单电机驱动角插值，Roll3/grip不联动，Yaw等未选轴不参与准入；夹爪面板沿原机构动作联动。派端只运行h7_debug_bridge.py的串口/TCP/网页服务，不启动ROS或模型求解。Roll3/grip联动使用两者较大周期共同更新；不补发积压周期。增大周期后的实际闭环效果和驱动超时需台架验证。
`ArmTransmission_t`先列ratio/reversed，末尾的control_min_rad/control_max_rad为H7换算后的控制侧rad范围；先限幅再编码电机目标。RS05使用累计控制角，grip范围约束驱动角而非开度；当前无限边界表示尚未填写实测值。
正式 USB 的逐电机标零复用旧驱动动作，不取消运动、不修改使能/目标，也不续租运动。
当前 COMTool-x 面板和标零方法见 `../tools/comtoolx/README.md`；原版 COMTool 说明保留在 `../tools/comtool/README.md`。

## 公共库与保留源码

公共算法、设备驱动、协议、DWT、HAL/CMSIS、FreeRTOS 和 USB 库统一在 ../Shared 维护。
之前移除的通用库已从源码备份恢复，当前没有使用的库保留源码但不加入编译。
机械臂专用算法恢复在 SlaveArm/User/Algorithm/Arm，腿部 VMC 恢复在 Chassis/User/Algorithm/VMC。
板间收发、输入许可、控制任务和硬件回调仍由本工程直接实现，没有臂/底盘切换宏。
MasterArm 当前仅保留目录说明，尚无可编译业务工程。共享目录职责和维护方式见 ../Shared/README.md。

## USB历史与网页输入

从臂业务编解码位于 `Shared/Protocol/ArmUsb/arm_usb_messages.[ch]`；同级BoardLink只负责通用字节组帧。[UsbTask](../User/APP/usb_task.c) 持有 FIFO 和协议状态，Keil 可通过 `g_arm_usb` 观察。CDC 回调复制接收数据、标记完成或复位，并通知 UsbTask。

64组×512B待发送FIFO保留历史，每10ms采一组；USB忙时等待，完成回调唤醒续发，满时丢弃新组计数，断开/复位清空。单独在途副本在完整CDC传输完成前不复用。

实体输入优先于网页。来源切换时撤销旧动作并重建边沿，已使能的臂保持承重。网页接管时的初始下位仅建立基准，实体遥控的真实下位立即失能。新来源须先实际下位再上拨才能发起运动。网页复用DBUS校验、解码、边沿与USART10转发；失联不伪造主动SW2失能，沿用机械臂失联停止保持、底盘撤销许可的处理。完整操作与软件/硬件验证边界见V1说明。

网页各页面是派端唯一遥控实例的视图。WebSocket事件应答维护页面连接，操作只提交变化的控件；同一控件最后一次有效操作生效。失焦清理本页拥有的瞬时输入，最后页面关闭/全部超时才撤销网页来源，实体输入仍优先。

两台RS05长失联后共同重建坐标分支，不永久屏蔽角度观测；已有闭合/行程基准保留，原始标零或明确原始坐标调试仍使其失效。普通反馈丢失/失能取消旧动作，未完成自动寻零仍按失败处理。相对开合分支无法确定时不发布有效开度，也不以新鲜电机角度冒充已知开度。
