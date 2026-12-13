# HWT6033-TTL 驱动

本目录接入维特智能官方 WIT 标准串口协议 SDK，并提供适用于本工程 STM32H7 HAL 的薄适配层。

## 上游来源

- 官方仓库：<https://github.com/WITMOTION/WitStandardProtocol_JY901>
- 固定提交：`e8f4e3afc02263e2ef15052dc758f45efaebe12f`
- 上游路径：`Linux_C/normal`
- 原样引入：`REG.h`、`wit_c_sdk.h`、`wit_c_sdk.c`
- 工程适配：`HWT6033.h`、`HWT6033.c`

本工程采用上述固定提交的 `Linux_C/normal` C 实现，由适配层绑定 STM32H7 HAL 串口发送、延时和数据更新回调。

> 上游仓库在上述提交中未提供 LICENSE 文件。若需要对外分发这些源文件，请先向维特智能确认授权范围。

## 串口边界

驱动不自行选择 UART，由应用层显式绑定可用句柄。当前底盘 UART5 接收 DBUS 遥控，USART10 预留板间通信，Stepper 已使用 CAN3；从臂的 USART10 用于板间通信。各板的串口职责以本板 usart.c、bsp_uart.c 和任务调用为准，启用 HWT6033 前需核对引脚、DMA 和回调归属。

串口应配置为：

- 8 数据位、无校验、1 停止位；
- 波特率与传感器当前设置一致，WIT 标准协议默认值为 9600 bit/s；
- 传感器 TX 接 MCU RX，传感器 RX 接 MCU TX，双方共地；
- 供电与 TTL 电平必须以具体 HWT6033-TTL 硬件手册为准。

## 最小接入

当前 Chassis 和 SlaveArm 的工程清单均未编译本驱动。启用前，将本目录的 `HWT6033.c`、`wit_c_sdk.c` 加入目标工程，并添加本目录的头文件搜索路径。驱动不启动 DMA 或注册 UART 接收回调，接收链路由应用层接入。

在串口初始化完成后绑定句柄（`huartX` 替换为实际句柄）：

```c
#include "HWT6033.h"

HWT6033_Init(&huartX);
```

在对应串口的 DMA/空闲接收回调中投递原始字节：

```c
HWT6033_FeedData(rx_buffer, received_length);
```

在任务中读取一致的数据快照：

```c
HWT6033_Data_t imu_data;

if (HWT6033_CopyData(&imu_data) == HWT6033_STATUS_OK)
{
    /* imu_data.acceleration_g / angular_velocity_dps / angle_deg */
}
```

`HWT6033_CopyData` 成功表示完成快照复制；判断是否收到新数据还需检查 `update_flags` 和 `last_update_ms`，累计更新标志可用 `HWT6033_TakeUpdateFlags()` 读取并清除。

如需修改输出速率、输出内容、校准或波特率，可在 `HWT6033_Init` 之后调用 `wit_c_sdk.h` 提供的官方接口。相关接口包含阻塞发送和延时，只能在任务上下文调用；随后用 `HWT6033_GetLastTransmitStatus()` 检查底层 HAL 发送状态。
