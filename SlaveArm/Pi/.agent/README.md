# SlaveArm Pi 桥接与部署

## 工作要求与经验

- 本分区负责泰山派与 H7 的 USB 桥接、上位机 TCP 接入、网页遥控服务和 systemd 部署。网页承载遥控器输入语义，控制许可与执行归 H7。
- 左臂电机测试链路见 [桥接脚本](../corig_left_arm_v1/h7_debug_bridge.py)和 [corig-left-arm.service](../corig_left_arm_v1/corig-left-arm.service)。重补和实机规划链路见 [桥接脚本目录](../corig_gravity_tuning/scripts)、[corig-arm-bridge.service](../corig_gravity_tuning/corig-arm-bridge.service)和 [桥接测试](../corig_gravity_tuning/tests/test_h7_debug_bridge.py)。旧 USB 工具和服务见 [arm_usb.py](../arm_usb.py)与 [arm-usb.service](../arm-usb.service)。
- 在固件仓库根目录的 Linux 环境运行 `python3 -m unittest discover -s SlaveArm/Pi/corig_gravity_tuning/tests`。服务单元中的绝对路径指向设备上的安装位置。
- 验证先核对设备上实际运行的服务、脚本版本、串口和 H7 反馈。同一 USB 设备只由一个桥接服务写入。分别记录本地测试、部署和设备端结果。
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

### 发布与回退

1. 在 Pi 上运行 `systemctl show corig-arm-bridge.service -p WorkingDirectory -p DropInPaths -p ActiveState` 和 `systemctl cat corig-arm-bridge.service`。记录实际工作目录与最后生效的覆盖文件。默认单元保留原有 USB 设备、TCP 18791 和 HTTP 8080 配置。
2. 在 `/home/xuyan/workspace/corig_gravity_tuning/` 下用 `mktemp -d` 创建本次目录，从当前工作目录复制完整运行树，再通过 SFTP 更新本次发布的 `scripts/`、`web/` 和 `tests/` 文件。用 Windows 源文件 SHA-256 对比 Pi 的 `sha256sum`。在新目录运行 `python3 -m unittest discover -s tests`，通过后再切换。
3. 重启会短暂中断网页遥控和 CoRig。在获准的切换窗口，重启前再次从 Windows 读取 `/api/arm`，确认 `usb_feedback_live` 为真，并且本次反馈的 `feedback.flags & 1` 等于零。保留上版目录；若覆盖文件已存在，先保存其原内容。覆盖文件位于 `/etc/systemd/system/corig-arm-bridge.service.d/`，本次使用的名称见下方部署记录。在新版本目录准备只含 `[Service]` 和 `WorkingDirectory=<新目录绝对路径>` 的文件，用 `sudo -n install -m 0644` 安装到已核对的覆盖文件路径，然后执行 `sudo -n systemctl daemon-reload` 和 `sudo -n systemctl restart corig-arm-bridge.service`。
4. 分别运行 `systemctl is-active corig-arm-bridge.service`、`systemctl is-enabled corig-arm-bridge.service` 和 `systemctl show corig-arm-bridge.service -p WorkingDirectory --value`。从 Windows 连读两帧，确认相对切换前已建立新 USB 会话、同一新会话内设备 `time_ms` 递增，再看 `feedback.timed_reference`、`feedback.compact_stream`。能力位用于确认协议可用；实际采用点号要在操作者发起的轨迹中核对。
5. 若切换后服务或反馈未恢复，原先存在的覆盖文件恢复原内容；本次新建的覆盖文件只撤掉该文件。重新执行 daemon-reload、restart，并核对旧目录、服务与新鲜反馈。

## 部署核验

- 2026-12-01 复核泰山派实际运行 `corig-arm-bridge.service`，状态为 `active`，开机自启为 `enabled`。systemd 覆盖后的工作目录为 `/home/xuyan/workspace/corig_gravity_tuning/pi-torque-observer.RTHemxAU`。正在运行目录中的桥接脚本及协议模块与本地 SHA-256 一致，`/api/arm` 返回新鲜的 H7 v3 反馈及力矩分项。
- 2026-12-02 已在 H7 失能时切换称重采样版本。桥接服务通过 `zz-weighing.conf` 使用 `/home/xuyan/workspace/corig_gravity_tuning/pi-weighing.lvLofO`，上一版工作目录仍保留。现场核对服务启动、新 USB 会话、设备时间递增及 Windows 读取；称重历史通过 `GET /api/weighing` 获取，运动继续走原有 ROS 定时轨迹通道。

- 2026-12-03 已在 H7 失能时切换紧凑轨迹桥接。当次 `corig-arm-bridge.service` 为 active/enabled，`zzzz-compact-stream.conf` 将工作目录切到 `/home/xuyan/workspace/corig_gravity_tuning/pi-compact.bcGYgDZO`，上版 `pi-torque-sources.2kQcrP7w` 保留。设备端桥接测试通过。Windows 读到新会话 61095222、设备时刻 291837 和 292064 ms，以及 `compact_stream` 和 `timed_reference`。该轮收尾时路由转到 Meta，后续 SSH 和 HTTP 复查超时。

## 当前工作

- 重连后先从 Windows 确认新鲜反馈，再在用户显式发起轨迹时核对同一会话和段号的收到数、采用数。七轴紧凑协议的能力协商、旧格式回退、200 ms 控制租约和 ROS／Pi 的 100 ms 连续性检查见[执行回执说明](../../docs/usb_communication.md#七轴定时轨迹和执行回执)。
