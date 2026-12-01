# Shared 公共工具

## 工作要求与经验

- CubeMX 重生成后的共用修复实现在 [post_generate.ps1](../cubemx/post_generate.ps1)。由各板自己的入口传入工程根目录，从臂入口为 [post_generate.cmd](../../../SlaveArm/tools/cubemx/post_generate.cmd)。
- 修改工程修复脚本时，核对 ARM Compiler 6 的 FreeRTOS 端口及 Keil、EIDE 对 `Shared` 的引用。用实际受影响的工程验证修复结果，构建结果和 CubeMX 图形界面完整重生成的结果分别记录。
- [自定义控制器串口监视工具](../custom_controller_serial_monitor.py)维护在本分区。从臂专用的调试与联调工具归 `SlaveArm/tools`。

## 当前工作

无。
