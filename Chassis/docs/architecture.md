# Chassis 工程与控制链

Chassis 是独立的 STM32H723 底盘固件。底盘接收自己的遥控器，公共驱动和算法通过 `../Shared` 引用。源码中的默认配置启用四腿控制、关闭龙门架执行。

## 模块职责

| 模块 | 职责 |
| --- | --- |
| `rc_system.c` | UART5 的 18 字节 DBUS 双缓冲 DMA 接收、帧校验、遥控快照和边沿发布、离线检测与接收恢复 |
| `input_task.c` | 根据本地遥控快照和已执行阶段选择请求，消费拨杆/波轮边沿，切换动作与柔顺悬挂 |
| `chassis_task.c` | 麦轮与履带速度闭环、腿部力矩控制、独立归零、动作表、反馈保护及可选龙门架控制 |
| `ins_task.c` | BMI088 采样、Mahony 姿态解算和完整姿态快照发布 |
| `service_task.c` | 状态灯与 UART7 VOFA 发送 |
| `board_link_system.c` | 保留 USART10 板间协议；收到 REMOTE 只记录链路状态，不覆盖 UART5 的 `remote_ctrl` |

控制链为：**UART5 DBUS → RcSystem → InputTask → ChassisTask → CAN**。当前 `BSP_USART_Init` 中的板间启动和 InputTask 中的板间处理调用均关闭。后续多遥控器的仲裁尚未实现，当前工程不依赖从臂转发遥控指令。

## 总线与反馈

| 总线 | 设备 | 控制与反馈 |
| --- | --- | --- |
| CAN1 | 四台 M3508 麦轮 | H7 速度 PID；标准帧 `0x200` 电流，反馈 `0x201`～`0x204` |
| CAN2 | 四台 J4340 腿电机 | 外部位置/速度 PD 计算 MIT 力矩；反馈 `0x11`～`0x14` |
| CAN2 | 龙门架 Z 轴 J4310 | ID 5，反馈 `0x15`；执行由龙门架开关控制 |
| CAN3 | 两台 M3508 履带 | H7 速度 PID；标准帧 `0x200` 的前两槽，反馈 `0x201`、`0x202` |
| CAN3 | 龙门架 X 轴 Stepper | 地址 3；扩展帧命令与 `0x300`～`0x304` 五包系统状态回复 |

CAN3 的标准帧进入履带解析，扩展帧进入 Stepper 解析。RX FIFO0 配置为 8 个元素，`.ioc` 与 `fdcan.c` 保持一致。Stepper 每 20 ms 查询一次；完整反馈发布后，底盘按 50 ms 判断时效。驱动的命令、分包、单位和读取接口见 [Stepper 说明](../../Shared/Devices/Stepper_Motor/README.md)。

四腿和龙门架反馈在临界区内取时并复制，锁外检查有限数值。四腿共用一次快照读取，避免取时与 CAN 更新交错导致无符号时间差异常。

## 任务与姿态采样

| 任务 | 目标频率 | FreeRTOS 优先级 | 栈 |
| --- | ---: | --- | ---: |
| InputTask | 1000 Hz | Realtime | 2048 B |
| InsTask | 500 Hz | High | 2048 B |
| ChassisTask | 500 Hz | Normal | 2048 B |
| ServiceTask | 100 Hz | Low | 1024 B |

任务入口由 `.ioc` 生成到 `Core/Src/freertos.c`，USER CODE 区调用各模块的 Run 函数。Chassis、INS 和 Service 超期后会阻塞让出 CPU 并重建周期基准。目标频率不是实机测得频率。

BMI088 使用本地连续 SPI 传输，单次 HAL 超时 2 ms；失败后等待 10 ms 重试，不发布失败帧。恢复首帧以目标周期解算，避免对缺失采样区间外推。姿态预热 5 s，预热期间仍发布快照，但 `INS.ins_flag` 保持 0。VOFA 默认通过 UART7 以 Service 周期发送 Roll/Pitch/Yaw、Gyro XYZ、Accel XYZ 共 9 通道。

## 阶段、动作与保护

完整操作步骤见 [遥控与调参](motor_bringup.md)。四腿正常使能不依赖本次上电归零结果；电机已有零位继续使用。

- DOWN→MID 进入待命，MID→UP 执行初始位，UP→MID 进入扩展控制。
- 普通 MID→DOWN 执行着地后失能；UP 直接到 DOWN 或自动动作期间拨到 DOWN 执行停止保护。
- SW2=DOWN 时，波轮新下拨一次触发四腿独立归零。运行期间的重复触发会被消费并丢弃。
- 每台腿电机独立寻位、保存零位和确认失能；`leg_homing_status[0..3]` 分别记录结果。共用 DONE 只表示所有电机结束。
- 动作表按通道定义开始时间、目标、移动和跟踪时间。初始位为 800+300 ms，着地为 1400+300 ms，不含使能/失能等待。
- 麦轮故障停止麦轮组，履带故障停止履带组。普通保持中的腿故障失能腿组；姿态自动流程故障转入 STOP。
- 普通遥控离线时停止行走，已使能且无故障的腿保持已有目标；已接受的自动流程按阶段继续。遥控恢复不会生成首帧伪边沿。

`CHASSIS_LEG_CONTROL_ENABLED` 默认 1，`CHASSIS_GANTRY_CONTROL_ENABLED` 默认 0。龙门架执行关闭时仍查询反馈，并周期请求 X/Z 失能。X 归零速度与 Z 归零力矩默认 0，伸出/安装/返回动作表为空占位，不能直接视为已标定完成的动作。

柔顺悬挂默认运行状态关闭，仅在 ACTIVE 阶段、SW1=MID 时通过波轮切换。其承重估计、渐变和慢速补偿参数仍需实机调试；退出阶段或故障时清理内部状态。

## 构建与 CubeMX

- Keil：打开 `MDK-ARM/CtrlBoard-H7_IMU.uvprojx`，使用 ARM Compiler 6；工程记录版本为 6.16。
- EIDE：打开 `CtrlBoard-H7_IMU.code-workspace`，选择 `CtrlBoard-H7_IMU` 的 AC6 目标。`.eide/eide.yml` 已与本地 Keil 同步：87 个工程文件、30 个头文件目录及一致的宏定义；公共库只引用 Shared 一份。
- CPU 为 Cortex-M7，双精度硬件 FPU，C99、MicroLIB。Flash 为 `0x08000000` 起 1 MiB；链接内存配置与 Keil 保持一致。
- CubeMX 重生成后运行 `tools/cubemx/post_generate.cmd`，恢复 Shared 引用和 AC6 FreeRTOS 端口。该脚本不自动同步 EIDE 清单；修改编译源文件后需同时检查两个工程。
- 拉取和移动工程时保留仓库目录结构。需要同时包含 Chassis 和 Shared；不要把 CubeMX 生成的本地 Drivers/Middlewares 再加入编译。

主机基础测试入口、覆盖范围与实机检查项见 [测试说明](../tests/README.md)。编译和主机测试不证明电机方向、机械零位、动作参数及实际运行频率已经通过实机验收。

## 源码与历史保留

`User/Algorithm/VMC` 和 Shared 中当前未启用的库继续保留，未使用不等于可以删除。旧测试与诊断备份只供历史对照；当前不使用 `g_task_diag` 或 `g_ins_spi_diag`。生成固件、调试状态、诊断媒体与迁移备份不纳入功能提交。
