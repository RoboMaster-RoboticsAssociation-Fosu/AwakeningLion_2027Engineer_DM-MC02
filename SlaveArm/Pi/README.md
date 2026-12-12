# 泰山派右臂控制与阻抗对照

[实机位置控制源码快照](vr_right_arm_load_compensation_ws/README.md)来自 2026-12-13 核对的 WSL 工作区，含模型、脚本、生成的 QP 源码和回放结果。日常发布默认读取下文的 WSL 工作区，仓库快照不会自动同步。恢复时在 Linux 检出以保留脚本权限和符号链接。

下表中的 right_arm_impedance_ws 与 vr_right_arm_ws 配套用于有线阻抗离线构建。它们与实机位置控制快照分别维护。

| 位置 | 内容 |
|---|---|
| `right_arm_impedance_ws/src/right_arm_impedance_sim/native/` | `wired_loop.hpp` 调度，`wired_kernel.hpp` 执行带力矩约束的阻抗计算和动量观测，`wired_mpc.cpp` 计算预测参考 |
| `right_arm_impedance_ws/src/right_arm_impedance_sim/scripts/h7_compare` | 板端 ROS 入口，向同进程内的 `pi_wired_impedance` C++ 控制线程交付已规划参考并发布观测 |
| `vr_right_arm_ws/` | 板端构建所用的单臂模型和规划器源码 |
| [`arm_bridge/`](arm_bridge/README.md) | 独立 CMake 工程，持有 USB CDC，向板端控制器提供 Unix 定长二进制通道，向 CoRig 和网页提供命令、遥控与采样 |
| [`corig_left_arm_v1/`](corig_left_arm_v1/) | 左臂 V1 的独立电机测试和 ROS 调试入口 |
| `../CtrlBoard-H7_IMU.ioc`、`../User/APP/usb_task.c` | H7 的 CubeMX 任务配置和 USB 任务实现 |
| [`right_arm_impedance_ws/results/wired_offline/`](right_arm_impedance_ws/results/wired_offline/) | 每个离线用例的输入、响应和保护结果 |

右臂共用桥原先在 `Pi/corig_gravity_tuning`，其服务、网页和测试已移到 `arm_bridge`。旧根目录 USB 探针及服务已移除。[电脑端重补 CoRig 工程](../tools/corig_gravity_tuning/README.md)仍由上位机工具分区维护，通过共用桥采样和控制。

## 在 Windows 离线构建

在 PowerShell 切到本目录后运行。使用已配置好 ROS 2 Jazzy、colcon、Eigen、pybind11 和项目依赖的 Ubuntu-24.04-E。

```powershell
wsl -d Ubuntu-24.04-E -- bash ./build_wired.sh
```

脚本在 WSL 临时目录安装 `arm_bridge`，复制并构建两个 ROS 工作区，以 `PI_NATIVE_CONTROLLER=ON` 链接独立桥的 IPC 头文件，再运行桥接和 `h7_compare` 回归。编译产物属于当前 Linux 平台，派端部署需要 ARM64 构建。仅构建共用桥时，使用[独立桥构建入口](arm_bridge/README.md#独立构建)。H7 的 Keil／EIDE 构建和 HEX 位置见[固件构建说明](../User/.agent/README.md#windows-构建与主机回归)。

## 泰山派日常增量发布

在 Windows 的 PowerShell 从本目录运行，使用 Python 3.11+、已配对的 SSH 密钥和 `Ubuntu-24.04-E`。默认读取 WSL 的 `/home/xuyan/workspace/vr_right_arm_load_compensation_ws`，可用 `--workspace` 指定工作区。

| 改动 | 检查命令 |
|---|---|
| USB 桥 Python 或网页遥控 | `python .\pi_release.py check --bridge` |
| Pi ROS Python 或已有 launch 入口 | `python .\pi_release.py check --ros` |
| Pi `right_arm`、静态规划库 C++ 或 `planner/model/right.urdf` 碰撞模型 | `python .\pi_release.py check --planner` |

可组合以上选项，省略选项时检查两组脚本。检查按内容哈希列出差异。脚本改动直接比较文件，`--planner` 复用 WSL 内的 Ninja 对象文件。桌面 CoRig/RViz 改动继续在 WSL 的桌面工作区构建。

新环境先在 WSL 安装 `g++-13-aarch64-linux-gnu`、`binutils-aarch64-linux-gnu` 和 `ninja-build`。脚本也识别 `~/.cache/corig-arm-build/toolchain/root` 内解包的 GCC 13 工具链。首次从 Windows 执行 `python .\pi_release.py prepare`，从板端现有发布目录获取 CMake 编译参数和 ARM64 依赖。更换板端发布目录、升级 ROS/系统库后重新准备。若日常改动涉及 CMake、ROS 接口包、原生 USB 扩展或新增安装入口，按完整发布流程更新对应组件，再刷新快照。

回归通过后，将相同命令的 `check` 改成 `stage` 可把改动暂存到 Pi 的 `verify/release.*`，用于隔离验证。确认 H7 失能后用 `apply` 安装。本次有变化的文件才会复制并触发对应服务重启。脚本保留上一版文件，检查两个服务和新鲜 USB 反馈，启用失败时恢复备份。

## 离线验证边界

2026-12-07 的 Windows 候选版以实测 USB／CAN 时序修正阻抗预测。[时序修正和故障回放](right_arm_impedance_ws/results/wired_offline/retune_20261207.md)记录首轮基线，[推压与跟随重调](right_arm_impedance_ws/results/wired_offline/response_20261207.md)记录本轮候选、对照结果及原 RViz 脚本的启动选项。以下为此前版本的对照记录。

`old` 是原生控制核基线；`100`、`200` 是新控制核的两种反馈频率。三个姿态各测六个有符号平移推力方向，以及平移、旋转各三轴的正反向跟随。空夹测试假定链路延迟 8 ms。接触用例施加 30 N，持续 300 ms。“开始抵抗”指关节指令去掉施力前力矩后，在外力映射方向上达到 10% 的反向分量。

在这组空夹仿真中，200 Hz 版本开始抵抗的中位时间为 25 ms，原版本为 43.75 ms。200 Hz 下仍有 13/18 个外力用例触发保持。36 个跟随用例均完成，进入并保持在 10% 误差带的中位时间为 351.25 ms，原版本为 225 ms。当前结果尚未达到两倍跟随速度目标。派上计算耗时、USB 延迟分布和实臂手感待台架测量。

额外验证覆盖 400 g 负载与空夹阻尼倍率 0.7、1.3。400 g 下 36 个跟随用例完成，18 个外力用例中 12 个触发保持。调整阻尼后，空夹外力用例仍各有 13 个触发保持，因此保留原阻尼。

## 部署和台架验收

切换使用同一批次的 `arm_bridge`、派端阻抗工作区和 H7 HEX。设备端运行目录、核验和回退记录见 [Pi 部署记录](.agent/README.md#部署核验)。现场操作和诊断入口见 [CoRig 末端阻抗对照](../tools/corig_cartesian_impedance/README.md)。

台架先核对新 USB 会话、同一 H7 选择号下的快帧、力矩接收与八电机 CAN 下发。用帧号关联 Pi 的读包至写完力矩时间和 H7 自身时钟内的采样至 CAN 下发时间，分别统计尾延迟及各轴反馈年龄。随后核对电脑断开／重连、力矩停流后的保持与首因提示、撤权后重新接管、两种负载下的阻抗，以及受阻释放、停止距离和承重交还。

首轮性能目标为 Pi 读完反馈至写完对应力矩 P99 ≤ 2 ms、P99.9 ≤ 5 ms，H7 采样至对应力矩发上 CAN P99 ≤ 8 ms。这些指标用于台架对照，停流保持按 H7 的源反馈时效与当前会话许可执行。
