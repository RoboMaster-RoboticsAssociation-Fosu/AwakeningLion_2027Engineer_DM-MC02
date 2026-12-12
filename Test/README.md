# 接近开关串联测试

DM-MC-Board02，STM32H723VGT6。打开 `ProximitySwitch.ioc` 可重新生成代码，打开 `MDK-ARM/ProximitySwitch.uvprojx` 可构建。测试代码和 UART7 状态发送位于 `Core/Src/main.c` 的 `USER CODE` 区域。

VS Code 可以打开仓库的 `CtrlBoard-H7.code-workspace`，也可以单独打开 `Test/ProximitySwitch.code-workspace`。EIDE 初次加载时默认选中 `Test : CtrlBoard-H7_IMU`。点击 `Build`（构建）前可用绿色圆点确认活动工程。ARM Compiler 6 生成的 HEX 位于 `Test/build/CtrlBoard-H7_IMU/Test.hex`。

## 接线

| 导线 | 接到 |
| --- | --- |
| A、B 的棕线 | 24 V 电源正极 |
| B 蓝线 | 24 V 电源负极，同时接 H7 GND |
| B 黑线 | A 蓝线 |
| A 黑线 | 原板右上角最上面一组 PWM 接口的 PE13 信号脚 |

接板前保持 A 黑线与 GPIO 断开，测量 A 黑线对电源负极，检查各组合及切换时的电平是否适合 3.3 V 输入。若使用扩展板，在 CubeMX 中将 `PROXIMITY` 改到 `PE14`，设置为 `GPIO_Input / Pull-up`，然后重新生成和构建。

## 验收

烧录后，在串口工具打开烧录器的 COM 口，设置 `115200 8N1`，关闭流控。H7 的 UART7 `PE8 / TX` 接烧录器的 `RX`，两边 `GND` 共地。状态变化时发送一行，状态稳定时每 250 ms 重发一行。

```text
raw=1 both_detected=0
raw=0 both_detected=0
raw=0 both_detected=1
```

固件每个 1 ms SysTick 读取一次，连续读低满 20 ms 后置位，首次读到高电平时清零。

板载 WS2812B 由 `PA7 / SPI6_MOSI` 驱动。灯色跟随 `both_detected`，不依赖串口是否打开。

| A | B | 原始 GPIO 电平 | `both_detected` | 板载灯 |
| --- | --- | --- | --- | --- |
| 未触发 | 未触发 | 高 | 0 | 绿 |
| 触发 | 未触发 | 高 | 0 | 绿 |
| 未触发 | 触发 | 高 | 0 | 绿 |
| 触发 | 触发 | 低 | 20 ms 后为 1 | 红 |

分别验证 A 先触发和 B 先触发。双触发后释放任意一只，结果应在下一次采样时清零。通过电压测量和串口读数共同确认实物行为。
