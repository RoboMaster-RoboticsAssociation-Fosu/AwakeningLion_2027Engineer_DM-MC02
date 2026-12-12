# 右臂 USB 桥

USB 桥可脱离 ROS 和各 CoRig 工程单独构建。服务入口为 [`h7_debug_bridge.py`](scripts/h7_debug_bridge.py)。它加载 C++ 原生模块 `arm_usb_port`，由该模块独占 USB CDC，负责 BoardLink 解帧、CRC 和收发调度。Python 负责网页遥控、CoRig 命令、采样历史，并按 H7 许可启停板端 ROS 进程组。

桥和控制器通过本机 Unix `SOCK_SEQPACKET` 交换[定长二进制消息](include/arm_bridge_ipc.hpp)。控制器按 USB 会话号和 H7 选择号接管，以新到达的 `0x2D` 反馈计算七轴关节侧力矩。桥在写 USB 时统一分配线序号，先写完已发出部分字节的帧，并按 H7 源反馈时刻及派端排队耗时淘汰过期力矩。H7 撤权后结束本次连接，重新授权后使用新鲜反馈接管。[配套 H7 报文](../../docs/usb_communication.md#上位机控制模式附加力矩)列出帧长及目标周期。

上位机位置控制使用常驻 ROS 适配器，桥向其通告 H7 授权。动作 13 修订号 2 只交付开度，位置 PID 在 H7 上运行。按许可启停子进程的 ARM_IMPEDANCE_ENTRY 属于旧阻抗链。核对运行模式时检查[报文修订号](../../docs/usb_communication.md#上位机控制模式附加力矩)和实际服务入口。

CoRig TCP 使用 `18791`，网页遥控和只读观察使用 `8080`。阻抗力矩通过本机二进制通道交付；CoRig 的重补、称重和动力学采样仍走各自的命令与采样入口。电脑观察端重连时同步最新状态，力矩会话由 H7 许可维持。

## 独立构建

在 Windows 的 WSL 或 ARM64 Linux 中，从此目录运行。需要 CMake、C++17、Python 3 开发头和 pybind11 的 CMake 包。

```bash
cmake -S . -B /tmp/arm-bridge-build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/tmp/arm-bridge-install
cmake --build /tmp/arm-bridge-build --parallel 2
cmake --install /tmp/arm-bridge-build
PYTHONPATH=/tmp/arm-bridge-install/scripts python3 -m unittest discover -s tests
```

[`../build_wired.sh`](../build_wired.sh) 可同时构建桥、规划器与阻抗工作区。部署使用 ARM64 构建，并与板端阻抗工作区、H7 HEX 配套更新。

## 离线验收

独立桥迁移时的记录为桥接回归 27 项通过，覆盖迟到力矩丢弃、观测端断开、控制器失联和下一次 H7 授权后的重新接管。同期 H7 的 GCC／Clang 回归通过，Keil 为 0 错误、0 警告。Windows WSL 伪终端跑三轮，桥接从读到反馈到对应力矩完整写出的 P99 为 0.42～0.49 ms。这个计时范围止于伪终端写出，实板 USB 与 CAN 计时见[台架验收项](../README.md#部署和台架验收)。

## 设备安装布局

仓库的 [systemd 单元](corig-arm-bridge.service) 默认工作目录为 `/home/xuyan/workspace/arm_bridge/current`，其中 `scripts/` 包含 Python 入口与 ARM64 扩展，另有 `web/`。USB 设备的固定路径来自 `/etc/default/corig-arm-bridge` 的 `H7_USB_DEVICE`。同一文件可用 `ARM_IMPEDANCE_ENTRY` 指定已部署的 [`run_pi_compare.sh`](../right_arm_impedance_ws/run_pi_compare.sh)。开机由 systemd 启动桥，阻抗工作区由 H7 模式许可启动。

切换前检查 `systemctl cat corig-arm-bridge.service`、生效的 `WorkingDirectory` 和 `DropInPaths`，避免旧覆盖文件继续指向历史目录。发布、回退及当前设备状态见 [Pi 部署记录](../.agent/README.md#部署核验)。
