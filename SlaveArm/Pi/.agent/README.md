# SlaveArm Pi 桥接与部署

## 工作要求与经验

- 本分区负责泰山派与 H7 的 USB 桥接、上位机 TCP 接入、网页遥控服务和 systemd 部署。网页承载遥控器输入语义，控制许可与执行归 H7。
- 左臂电机测试链路见 [桥接脚本](../corig_left_arm_v1/h7_debug_bridge.py)和 [corig-left-arm.service](../corig_left_arm_v1/corig-left-arm.service)。重补和实机规划链路见 [桥接脚本目录](../arm_bridge/scripts)、[corig-arm-bridge.service](../arm_bridge/corig-arm-bridge.service)和 [桥接测试](../arm_bridge/tests/test_h7_debug_bridge.py)。独立工程构建、安装和测试见 [arm_bridge](../arm_bridge/README.md)。
- 在安装原生扩展后运行 `PYTHONPATH="$prefix/scripts" python3 -m unittest discover -s SlaveArm/Pi/arm_bridge/tests`。服务单元中的绝对路径指向设备上的安装位置。
- 日常桥接脚本、Pi ROS 脚本和 `right_arm` 二进制可分范围检查、暂存和发布，见 [泰山派日常增量发布](../README.md#泰山派日常增量发布)。
- 验证先核对设备上实际生效的 `WorkingDirectory`、`DropInPaths`、入口脚本散列、串口和 H7 反馈。同一 USB 设备只由一个桥接服务写入。独立桥、C++ 控制器和 H7 HEX 按同批协议发布，分别记录本地测试、部署及设备端结果。
- [力矩观测与输出选择协议](../../docs/usb_communication.md#动力学分项与输出选择)由桥接服务按 USB 会话、设备采样时间配对，合并摩擦和惯量还须匹配逐轴有效掩码。缺少分项的帧保留缺失状态。部署后核对运行目录、脚本散列及 H7 实际回执。重启服务会短暂中断 CoRig 和网页遥控。
- 称重观察者通过只读 HTTP 读取按设备时间排序的七轴样本。称重显示超时与运动通信保护分别计时，重连后只使用新会话样本。

### Windows 到泰山派

Windows 是连接 Pi 的主机。先用 `Find-NetRoute -RemoteIPAddress 10.42.0.1` 查看实际网卡，再从 Windows 读取 `Invoke-RestMethod http://10.42.0.1:8080/api/arm -TimeoutSec 3`。曾出现目标路由落到 Meta、HTTP 和 SSH 一同超时，遇到同一现象先恢复 Pi 网络，再判断桥接服务。

已验证的 SSH/SFTP 客户端是 Windows Python 中的 Paramiko。地址为 `10.42.0.1:22`，账号为 `xuyan`。当前 Pi 的已信任 Ed25519 公钥保存在 Windows 用户 `.ssh/known_hosts` 的旧地址记录 `192.168.137.55` 下。以下代码复用该记录并核对设备身份；板子或密钥更换时应重新核实对应关系。

```python
from pathlib import Path
import paramiko

key_dir = Path.home() / ".ssh"
trusted = paramiko.HostKeys(str(key_dir / "known_hosts"))["192.168.137.55"]["ssh-ed25519"]
with paramiko.SSHClient() as pi:
    pi.get_host_keys().add("10.42.0.1", "ssh-ed25519", trusted)
    pi.connect("10.42.0.1", username="xuyan", key_filename=str(key_dir / "id_rsa"),
               allow_agent=False, look_for_keys=False, timeout=6, banner_timeout=6, auth_timeout=6)
    _, out, _ = pi.exec_command("hostname && id -un")
    if out.read().decode().splitlines() != ["rk3566-tablet", "xuyan"] or out.channel.recv_exit_status():
        raise RuntimeError("Pi 身份与目标设备不符")
```

### 历史 Python 桥发布与回退记录

当前源码版本使用独立桥工程的安装方法。以下旧工作目录仅供回溯设备部署。

1. 在 Pi 上运行 `systemctl show corig-arm-bridge.service -p WorkingDirectory -p DropInPaths -p ActiveState` 和 `systemctl cat corig-arm-bridge.service`。记录实际工作目录与最后生效的覆盖文件。默认单元保留原有 USB 设备、TCP 18791 和 HTTP 8080 配置。
2. 在 `/home/xuyan/workspace/corig_gravity_tuning/` 下用 `mktemp -d` 创建本次目录，从当前工作目录复制完整运行树，再通过 SFTP 更新本次发布的 `scripts/`、`web/` 和 `tests/` 文件。用 Windows 源文件 SHA-256 对比 Pi 的 `sha256sum`。在新目录运行 `python3 -m unittest discover -s tests`，通过后再切换。
3. 重启会短暂中断网页遥控和 CoRig。在获准的切换窗口，重启前再次从 Windows 读取 `/api/arm`，确认 `usb_feedback_live` 为真，并且本次反馈的 `feedback.flags & 1` 等于零。保留上版目录；若覆盖文件已存在，先保存其原内容。覆盖文件位于 `/etc/systemd/system/corig-arm-bridge.service.d/`，本次使用的名称见下方部署记录。在新版本目录准备只含 `[Service]` 和 `WorkingDirectory=<新目录绝对路径>` 的文件，用 `sudo -n install -m 0644` 安装到已核对的覆盖文件路径，然后执行 `sudo -n systemctl daemon-reload` 和 `sudo -n systemctl restart corig-arm-bridge.service`。
4. 分别运行 `systemctl is-active corig-arm-bridge.service`、`systemctl is-enabled corig-arm-bridge.service` 和 `systemctl show corig-arm-bridge.service -p WorkingDirectory --value`。从 Windows 连读两帧，确认相对切换前已建立新 USB 会话、同一新会话内设备 `time_ms` 递增，再看 `feedback.timed_reference`、`feedback.compact_stream`。能力位用于确认协议可用；实际采用点号要在操作者发起的轨迹中核对。
5. 若切换后服务或反馈未恢复，原先存在的覆盖文件恢复原内容；本次新建的覆盖文件只撤掉该文件。重新执行 daemon-reload、restart，并核对旧目录、服务与新鲜反馈。

## 部署核验

- 2026-12-01 复核泰山派实际运行 `corig-arm-bridge.service`，状态为 `active`，开机自启为 `enabled`。systemd 覆盖后的工作目录为 `/home/xuyan/workspace/corig_gravity_tuning/pi-torque-observer.RTHemxAU`。正在运行目录中的桥接脚本及协议模块与本地 SHA-256 一致，`/api/arm` 返回新鲜的 H7 v3 反馈及力矩分项。
- 2026-12-02 已在 H7 失能时切换称重采样版本。桥接服务通过 `zz-weighing.conf` 使用 `/home/xuyan/workspace/corig_gravity_tuning/pi-weighing.lvLofO`，上一版工作目录仍保留。现场核对服务启动、新 USB 会话、设备时间递增及 Windows 读取；称重历史通过 `GET /api/weighing` 获取，运动继续走原有 ROS 定时轨迹通道。

- 2026-12-03 已在 H7 失能时切换紧凑轨迹桥接。当次 `corig-arm-bridge.service` 为 active/enabled，`zzzz-compact-stream.conf` 将工作目录切到 `/home/xuyan/workspace/corig_gravity_tuning/pi-compact.bcGYgDZO`，上版 `pi-torque-sources.2kQcrP7w` 保留。设备端桥接测试通过。Windows 读到新会话 61095222、设备时刻 291837 和 292064 ms，以及 `compact_stream` 和 `timed_reference`。该轮收尾时路由转到 Meta，后续 SSH 和 HTTP 复查超时。

- 2026-12-04，末端阻抗桥接发布到 `/home/xuyan/workspace/corig_gravity_tuning/pi-cartesian.Yo54HAPm`，systemd 覆盖文件为 `zzzzz-cartesian.conf`。设备端 13 项测试通过，服务 active/enabled。切换后从 Windows 收到同一新会话内递增的 H7 反馈，兼容旧固件的紧凑轨迹能力。实机运动验收待操作者烧录 H7 后进行。

- 2026-12-05，末端阻抗回执桥接部署在 `/home/xuyan/workspace/corig_gravity_tuning/pi-effort-clock.j7WKHvaY`，保留上一版 `pi-motion-trip.vgXdVF9v`。设备端 21 项测试通过，服务 active/enabled。重启前后 H7 失能；新会话 3412292359 实测时间从 9327560 增至 9327932 ms。力矩回执将板端接受编号与同会话、同选择的源反馈时间关联。
- 2026-12-06，网页遥控退避与 H7 撤权提示版已部署到 `pi-remote-grace.BahLj2CC`，旧桥接目录 `pi-mode-impedance.i7iGhoHw` 保留，原 ROS 入口和服务覆盖文件备份在新版的 `deployment/previous/`。派上 52 项隔离测试通过，控制器回环 10.023 s 接受 691 帧。切换前后 H7 均失能，Windows 经 WLAN 2 在新 USB 会话 `2669173124` 连读 10 次新鲜反馈，设备时间从 5713022 递增到 5715974 ms，网页遥控已重连。实机带载和运动由操作者验证。

- 2026-12-06，选择号 5761130 的 H7 保持原因为 5，末端实测最大偏移 0.41 mm。桥接现先处理 USB 力矩再发送观测，桌面从关节反馈绘制实体，保持时通过只读 HTTP 继续观测。运行目录为 `/home/xuyan/workspace/corig_gravity_tuning/pi-effort-first.2PGscgeS`；同目录下 `run_pi_compare.sh` 在 H7 选择后启动 `ros-prefix`。上版服务覆盖文件保存在 `/home/xuyan/workspace/arm-fresh-tiMeJ2GY/previous.conf`。新 USB 会话为 1701602708，实机核验时 H7 失能。真派隔离回放 498 组现场反馈，8 mm 目标进入规划，桌面断开约 2.09 s 后同许可恢复。该次 20.004 s 接收 1994 个力矩帧，最大间隔 30.74 ms。带动力拖动留待操作者确认。

- 2026-12-06，阻抗实机分链路部署在 `~/workspace/corig_gravity_tuning/pi-hold-evidence.FKXEOn7E`。切换前后读取真实 H7 失能，Windows 在新会话 2898122943 读到设备时间 9908277、9908557 ms。闲置有线配置 `Wired connection 1` 的 end1 自动连接已关闭；Wi-Fi 热点继续提供服务。上一版为 `pi-effort-first.2PGscgeS`，原服务覆盖文件保存在 `~/workspace/.arm-link-HwM4R4cb/previous.conf`。真派隔离联测中桌面断开 2.1 s 后同次选择恢复，并读回已接受的 8 mm 目标。有线力矩停帧后，模拟 H7 在源帧年龄超过 150 ms 时保持，派在失能后仍能报告原因 5。真板的 150 ms 生效需要操作者烧录同批 Keil HEX。

- 2026-12-07，只读复核 `corig-arm-bridge.service` 仍为 `active`，生效目录仍为 `pi-hold-evidence.FKXEOn7E`。桥接入口和板端启动脚本的 SHA-256 均与 Windows 独立桥批次不同。Windows 经 `WLAN 2` 读到 H7 设备时间从 257312 递增至 257327 ms，H7 失能。该结果确认在用版本和反馈链路，板上固件版本及实机闭环待核验。

## 当前工作

- 2026-12-11，H7 失能且无授权时切换 `verify/release.kwSQDP3H` 的 `right_arm`，旧程序在该目录 `previous/`。只重启右臂 ROS 服务，运行散列与候选一致，USB 会话 3995245682 从 5111546 递增到 5117509 ms。WSL 与泰山派独立 ROS 域已核验 Menu 固定校准映射、Grip 换手、松手预览、重新授权、按下后目标锁定、回位失败和受阻撤回。手柄实机操作待验，服务重启后需重新校准。

- 2026-12-11，已在 H7 失能、无控制授权时切换 `verify/release.TLM32ceK` 的 `right_arm` 和 `model/right.urdf`，原文件在同目录 `previous/`。只重启右臂 ROS，USB 桥 PID 1329 未变，会话 3995245682 的设备时间从 4611195 递增到 4622203 ms。运行进程散列和已装模型均与候选一致。WSL 与板端隔离回放覆盖截图姿态直线回位、失败保留已有校准、Grip 受阻等待 STOP 确认后撤回，以及实测起点碰撞时停止。WSL 核验 326052 个网格三角面全部被包络覆盖。带载动作、实物间隙及撤回手感待操作者验证。

- 2026-12-11，实机夹爪全开时读到 100.007%～100.012%，原 ROS 转换省略了两条夹指轴，规划器因此拒收整帧。授权切换后，泰山派使用 `verify/release.mWpnqqAT` 的 `h7_observer.py`。转换仅将有效、有限且超过 100% 的开度按 100% 映射到 ROS 模型，原始 H7 反馈保留。离线回放确认越界样本仍有九个模型关节，规划器在同一许可下恢复就绪。操作者重新授权后，实机新选择号 2792049 的板端和桌面均为就绪，收到九个模型关节的反馈。重新授权验收时未提交运动目标。

- 2026-12-11，已切换实机 VR 末端预览与右手触摸板夹爪锁定。泰山派使用 `verify/release.LNSagVSB` 已验证的 `right_arm`、`h7_host_control` 和 `display_link`，原文件备份在该目录的 `previous/`。WSL 和泰山派隔离回放均覆盖实体按压边沿、松 Grip 时保持锁定、扳机对齐接管、超时及桌面接管。切换时 H7 失能，USB 会话 962041352 的时钟正常递增。修正桌面 RViz 显示项缩进后，实机 RViz 已订阅机器人描述、规划和 VR 预览，操作者确认界面恢复。实体手柄带载动作待验。

- 2026-12-11，经操作者授权切换右臂末端直控的逆解失败恢复版。WSL 源码在 `/home/xuyan/workspace/vr_right_arm_load_compensation_ws`，泰山派实装 `verify/release.unUjRZOU` 中通过隔离回归的 `right_arm`、`h7_host_control`、`h7_control_common.py`，旧文件保存在同目录的 `previous/`。回归覆盖一次失败只停止本段、保持回执与 STOP 请求号匹配、同一授权下下一次编辑从已采用参考起步，以及真实链路失效时丢弃待发目标。切换后两项服务 active，USB 会话 962041352 的设备时间从 409723 递增至 409935 ms。H7 失能，实臂动作待验。
- 2026-12-11 验证 WSL 到泰山派的 `right_arm` 交叉构建。完整构建加暂存 71.03 s，单独重编 `right_arm.cpp` 后构建与链接 69.11 s，包含板端哈希比对为 71.55 s，源码不变时检查 2.98 s。正式 `prepare` 后暂存在板端 `verify/release.1ZXSM7au` 的 AArch64 候选通过动态库检查及独立 ROS 域的位置接管与重连回归。两项在线服务保持运行。现场未枚举 H7 USB 设备，候选留在隔离目录。

- 2026-12-13 重新构建仓库独立桥并通过 29 项 WSL 测试。旧有线阻抗方案的 USB／CAN 延迟和停流保持仍待台架核验。
- 七轴定时轨迹重连后，从 Windows 确认新鲜反馈，并在操作者发起动作后核对同一会话和段号的收到数、采用数。能力协商、200 ms 控制租约和 ROS／Pi 的 100 ms 连续性检查见[执行回执说明](../../docs/usb_communication.md#七轴定时轨迹和执行回执)。

### 仓库源码与发布入口

[位置控制快照](../vr_right_arm_load_compensation_ws/README.md)与[阻抗对照工程](../README.md)分开维护。发布前核对 pi_release.py 实际读取的工作区、模型和脚本。实机切换前确认 H7 失能且无控制授权，按变更范围重启，核对运行散列和 USB 会话。规划器重启后重新校准。
