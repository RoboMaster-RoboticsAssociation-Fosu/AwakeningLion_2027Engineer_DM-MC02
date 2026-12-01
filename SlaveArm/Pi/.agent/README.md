# SlaveArm Pi 桥接与部署

## 工作要求与经验

- 本分区负责泰山派与 H7 的 USB 桥接、上位机 TCP 接入、网页遥控服务和 systemd 部署。网页承载遥控器输入语义，控制许可与执行归 H7。
- 左臂电机测试链路见 [桥接脚本](../corig_left_arm_v1/h7_debug_bridge.py)和 [corig-left-arm.service](../corig_left_arm_v1/corig-left-arm.service)。重补和实机规划链路见 [桥接脚本目录](../corig_gravity_tuning/scripts)、[corig-arm-bridge.service](../corig_gravity_tuning/corig-arm-bridge.service)和 [桥接测试](../corig_gravity_tuning/tests/test_h7_debug_bridge.py)。旧 USB 工具和服务见 [arm_usb.py](../arm_usb.py)与 [arm-usb.service](../arm-usb.service)。
- 在固件仓库根目录的 Linux 环境运行 `python3 -m unittest discover -s SlaveArm/Pi/corig_gravity_tuning/tests`。服务单元中的绝对路径指向设备上的安装位置。
- 验证先核对设备上实际运行的服务、脚本版本、串口和 H7 反馈。同一 USB 设备只由一个桥接服务写入。分别记录本地测试、部署和设备端结果。
- 力矩观测按当前 USB 会话与诊断时间戳配对，控制模式以 H7 回执为准。部署后复核 systemd 的实际工作目录、脚本散列及新鲜反馈。重启会短暂中断 CoRig 和网页遥控。

## 部署核验

- 2026-12-01 复核泰山派实际运行 `corig-arm-bridge.service`，状态为 `active`，开机自启为 `enabled`。systemd 覆盖后的工作目录为 `/home/xuyan/workspace/corig_gravity_tuning/pi-torque-observer.RTHemxAU`。正在运行目录中的桥接脚本及协议模块与本地 SHA-256 一致，`/api/arm` 返回新鲜的 H7 v3 反馈及力矩分项。

## 当前工作

无。
