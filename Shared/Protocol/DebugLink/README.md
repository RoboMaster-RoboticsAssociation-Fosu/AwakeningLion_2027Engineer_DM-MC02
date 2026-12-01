# DebugLink 命名数值调试协议

用于 MCU 与 COMTool 交换带名称的观测值和数值设置请求。
这是独立的 C99 编解码模块，不依赖 HAL、FreeRTOS 或特定串口。

## 当前接入

上传采用 COMTool 原生 ASCII 命名协议；下发沿用单变量 JSON set 命令及 LF 组帧。
从臂 `SlaveArm/User/APP/debug_link_system.c` 已通过 UART7 使用此协议上传，
并登记到从臂 Keil/EIDE 工程；`ServiceTask` 每 10 ms 调用 `DebugLinkSystem_Step()`。
底盘仍使用既有 VOFA 上传链路。

从臂默认上传八轴反馈角与实际下发目标角，共 16 项，名称为
`arm.<joint>.feedback_rad`、`arm.<joint>.applied_target_rad`，
其中 joint 为 `yaw`、`pitch1`、`roll1`、`pitch2`、`roll2`、`pitch3`、`roll3`、`grip`。
`DEBUG_LINK_ACTIVE_VIEW` 可选择链路状态、反馈与实际下发目标对比、遥控器或 INS 视图；
目标对比名称使用 `applied_target_rad`，链路状态名称使用 `link_state`。
遥控器为 `remote.ch0`～`remote.ch3`、`remote.iw`；INS 名称及单位见从臂源文件。

从臂在临界区中采集快照，锁外进行命名曲线编码；上一帧尚未发送完时跳过本次上传，
保持持久发送缓冲区不变。后台任务栈与 CubeMX 配置同步为 2 KB，以容纳浮点格式化。
UART7 同时支持下发：DMA2 Stream0 使用 256 字节循环接收缓冲，
IDLE、半满及全满通知将新数据搬入 512 字节私有环形缓冲，
ServiceTask 逐行解码并在 DebugLink 模块暂存白名单更新，UART 发送忙时仍处理接收。
InputTask 根据 `ARM_INPUT_SOURCE` 选择来源，再通过 `ArmTask_Notify()` 提交统一控制命令。
ArmTask 不包含 DebugLink 专用队列或枚举；观测通过 `ArmTask_ReadSnapshot()` 读取固定快照。
接收溢出或串口错误后清除残留数据，丢弃至下一 LF 再恢复命令解码；
上位机在这类错误后可先发送一个 LF 重新同步，然后重新发送需要的设置。
首次 ServiceTask 调用启动接收；不改变 UART7 的 115200、8N1 和 PE7 RX / PE8 TX 配置。

### 从臂可写参数

| 名称 | 单位 / 含义 |
| --- | --- |
| `arm.<joint>.target_rad` | 输出轴目标角，rad |
| `arm.<joint>.kp` | 电机内部 MIT Kp，N·m/rad |
| `arm.<joint>.kd` | 电机内部 MIT Kd，N·m·s/rad |
| `arm.<joint>.set_zero` | 数值 `1` 单次请求将当前位置设为电机零点 |

上述四种请求对全部八轴开放，区分大小写；其他名称（包括使能、反馈和实际下发目标）不可写。
当前默认输入来源为 `ARM_INPUT_SOURCE_DEBUG_LINK`；应用来源不消费这些上位机控制请求。
标零不检查失能、不暂停运控或修改目标，失败不自动重试，也没有执行应答。
例如向 yaw 轴依次发送以下三行，每行末尾追加真实 LF：

```json
{"type":"set","name":"arm.yaw.target_rad","value":0.25}
{"type":"set","name":"arm.yaw.kp","value":10}
{"type":"set","name":"arm.yaw.kd","value":0.5}
```

每条合法请求写入 ArmTask 的私有待应用区，下一控制周期消费；同轴同参数取最新值。
这三行各自生效，不是批量事务。串口任务不直接修改运控字段，因此 CAN 发送期间收到的
新配置也不会被本周期旧值的回写覆盖。参数只保存在 RAM，重启后恢复固件初值。
有限数值继续交由各厂商驱动按原协议量程限幅；本次未增加机械关节限位。

当前电机未装齐，ArmTask 使用逐轴独立调试策略：缺失、掉线、故障、使能超时、非法目标或
发送失败只记录该轴 `g_arm_task.motor_error[joint]`，不锁存整臂故障，也不阻断其他轴的使能和发送。
异常轴不发送运动命令；反馈恢复后由该轴重新对齐反馈角并独立确认使能，在线轴不重新对齐目标。
保留遥控总许可：失能时仍向全部轴发送失能命令，调参不会自动解除遥控失能。
遥控掉线冻结时拒绝新的目标请求，并清除尚未应用的目标请求，恢复后不回放；
Kp/Kd 仍可调整。上传的 `applied_target_rad` 仅在驱动成功提交该轴运动命令后更新，
发送失败保留此前值；未成功发送过时为初始值 0，不能据此推断电机已经执行。
这里的“实际下发”采用驱动返回的协议限幅值，位于整数编码之前，不表示电机到位或精确的编码量化值。
本版没有执行应答或参数回读。COMTool 使用方式见
[`SlaveArm/tools/comtool/README.md`](../../../SlaveArm/tools/comtool/README.md)。

## 线格式

上传每个变量独占一行；下发每个 JSON 对象独占一行，末尾均追加真实 LF（`0x0A`）。
接收命令也接受 CRLF。不发送字符串形式的反斜杠加 n。

### MCU 上传 COMTool 原生命名曲线

```text
$arm.yaw.feedback_rad,0.123,0.125
$arm.yaw.applied_target_rad,0.123,0.25
```

- 格式为 `$name,time_seconds,value` 加 LF；不启用 COMTool 可选校验。
- 时间由调用方 `uint32_t time_ms` 拆成秒和三位毫秒小数，不先转换为 float。
  一次快照的全部变量使用同一个时间；时钟回绕/复位后在上位机清空或重新连接。
- 一次编码 1～16 项，每项一行；名称不得重复，数值使用 9 位有效数字。
- 原版 COMTool 按帧内名称建立曲线；调整行顺序不会改变变量含义。
- 编码器一次校验并生成整个快照的全部行，不会在缓冲不足或数值非法时输出半个快照。

### 上位机下发 set

```json
{"type":"set","name":"arm.yaw.target_rad","value":0.25}
```

- 三个字段必须各出现一次，顺序不限；未知、缺失、重复字段均拒绝。
- 一帧只请求设置一个命名数值；不支持批量事务或任意 JSON 对象。
- 名称最多 63 字符，语法为 `[A-Za-z_][A-Za-z0-9_.]*`；区分大小写。
- 名称、固定字段及类型字符串不接受转义写法，也不接受中文名称。
- 数值必须符合 JSON number 语法，并可转换为有限的 binary32。
  接受指数和非零非正规数；拒绝 NaN、Inf、溢出及非零数下溢成零。
- 命令行在 LF 之前最多 192 字节，包含空白及可选的末尾 CR；数值 token 最多 47 字符。
- 解析器接受空格、TAB 和 CR，不接受注释、尾随逗号或同一行的第二个对象。

协议层只返回 `name/value`，没有按名称写内存的功能。应用层必须明确绑定允许设置的变量，
并负责权限、单位和业务范围校验。收到合法 `set` 不代表目标已经执行。
本版没有额外 CRC、序号或执行应答，业务需要确认结果时应另行定义应答契约。

## C 接口

```c
/* 由任务持有快照和发送缓冲区，避免占用小任务栈。 */
static char tx_frame[DEBUG_LINK_DATA_CAPACITY];
static DebugLinkParser_t rx_parser;
DebugLinkCommand_t command;

/* 用真实快照填写 entries；编码本身不访问控制任务或发送串口。 */
size_t length = DebugLinkProtocol_EncodeData(entries, count, sample_time_ms,
                                            tx_frame, sizeof(tx_frame));
/* length 包含 LF，不包含结尾 NUL；为 0 时没有可发送的新帧。 */

/* 在任务上下文中按顺序输入真实接收字节。 */
bool ready = DebugLinkProtocol_PushByte(&rx_parser, received_byte, &command);
/* ready 为 true 时，任务层才能对 command 做业务校验和分发。 */
```

`DebugLinkProtocol_DecodeCommand()` 可直接解码一行，输入不含 LF，无需 NUL 结尾。
零初始化解析器即可开始接收；断线或主动清空接收流时，由接收 owner 整体清零。

编码失败时输出缓冲区保持不变；解码失败或半帧时已有命令保持不变。
超长行、NUL 或非 ASCII 字节会使组帧器丢弃整行直到 LF，避免将坏帧后缀当成新命令。
每个解析器由一个接收 owner 独占；编码期间输入快照和名称必须稳定，输入输出不得重叠。
异步发送结束前不得覆盖发送缓冲区。

数值编码使用 `snprintf("%.9g")`，解码使用 `strtof`，无需堆分配。
运行库应保持 C locale；编码器会拒绝因 locale 变化而产生的逗号小数等非法数字。
这些操作应放在任务上下文，采集快照后再格式化，避免在 ISR 或临界区内运行。
最终任务栈占用和实时发送频率需要接入后测量。

## COMTool 对接方式

原版 Graph 页选择 ASCII（不勾选 Binary Protocol）即可解析上传，
无需 NDJSON 转换或自定义上传解析器。本工程外部插件复用原版 `Graph_Plot`，
在同一页面补充 16 路显隐/颜色设置及目标角、Kp/Kd 数值输入；COMTool 本体不改。
下发仍发送上面的 JSON set 行，普通串口助手也可构造相同命令。

上传频率按实际帧长和波特率配置；当前两板 UART7 为 115200、8N1，理论上限为
11520 字节/秒，集成时不能直接假定命名文本与原 JustFloat 在相同通道数下具有相同频率。

## 验证

在有 GCC、Clang、Node.js 和 Python 的主机执行：

```powershell
python .\tests\run_tests.py
```

测试直接编译生产源文件，包含黄金文本向量、精确容量、字段乱序、非法 schema、
浮点极值与确定性位模式往返、半帧/连续帧、超长行丢弃及恢复、失败输出不变。
同时使用真实 Node.js 验证 COMTool 上传文本和 `JSON.stringify` 下发的互操作，
并检查公共头文件的 C++ 兼容性。

从臂上传入口的主机回归命令（在 SlaveArm 目录执行）：

```powershell
python .\tests\run_debug_link_system_tests.py
python .\tests\run_arm_debug_tests.py
```

此回归对所有编译期视图核对实际曲线名称/数值/时间、临界区边界、UART 忙时缓冲保护、
发送失败后重试及非有限快照拒绝，同时覆盖全部 24 个可写名称、半帧/连续帧、未知名称拒绝、
RX 错误/溢出恢复及 HAL 接收失败重试。串口回归只替代主机 HAL/RTOS 和 ArmTask 发布边界，
收发函数与编解码器均使用真实生产实现。
`run_arm_debug_tests.py` 另行编译真实 ArmTask 和两类厂商驱动，只替代 CAN/RTOS 边界，
验证待应用参数、同参数最新值、发送期间调参、冻结及恢复、重新使能对齐、驱动限幅和失败值保留，
并覆盖任意一台电机单独接入、各轴使能失败/超时、单轴故障/掉线、单轴发送失败、
异常轴独立恢复和时钟回绕，核对其他轴始终继续运行。

ARM 侧按 Cortex-M7、C99、hard-float 和当前工程的 microlib 配置严格编译。
独立协议阶段已完成两板既有固件对象的临时验证链接；从臂接入阶段使用真实 Keil 工程构建。
CubeMX 在隔离副本重新生成后核对任务栈、USER CODE 保留区和新模块登记，同时核验原工程哈希。

`SlaveArm/tools/comtool/tests/test_comtool_adapter.py` 进一步让真实 C 编码输出进入原版 COMTool
解析/绘图控件，并让全部 24 个参数按钮的输出进入真实 C 命令解析器。
主机测试和 ARM 编译/验证链接均不能代替真实 UART、任务时序和电机实机验证。
