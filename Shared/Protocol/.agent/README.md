# Shared 通信协议

## 工作要求与经验

- 共享层维护帧格式、字段、校验和编解码。USB 收发队列、会话与动作交接由从臂的 `arm_usb_system` 负责。BoardLink 的板端路由和状态发布由各板工程负责。
- 修改 [ArmUsb 报文](../ArmUsb/arm_usb_messages.h) 时，同步检查 H7 与 Pi 的生产者和消费者。从固件仓库根目录运行 `python SlaveArm/tests/run_usb_tests.py`，检查报文向量、异常输入和接收恢复。改动紧凑轨迹时同时运行 [Pi 协议与桥接回归](../../../SlaveArm/Pi/.agent/README.md)，核对新旧格式选择、丢首点和丢回执后的恢复，并分别检查连续收到数与控制任务实际采用数。
- 扩展从臂观测时，核对现有诊断帧的长度、版本和字段语义。当前力矩观测作为独立帧传输，Pi 以同一会话和设备采样时间配对。具体契约见[从臂 USB 通信说明](../../../SlaveArm/docs/usb_communication.md)。
- 修改 DebugLink 时，先看 [协议说明](../DebugLink/README.md)，运行 [协议测试](../DebugLink/tests/run_tests.py)。涉及从臂命令处理时，从固件仓库根目录运行 `python SlaveArm/tests/run_debug_link_system_tests.py`。

## 当前工作

无。
