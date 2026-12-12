# SlaveArm 电脑端联调工具

## 工作要求与经验

- [单臂 VR 控制](../corig_right_arm_vr/README.md)使用右手柄与 WSL 独立右臂 ROS 仿真交互，运行入口为该目录的 `单臂VR控制.crpj`。改动手柄映射时，分别回放仅左手按键和右手输入超时，核对右臂保持静止及超时脱离跟随。
- 历史左臂 V1 上位机文档可在固件仓库根用 `git show 34d74fe:SlaveArm/tools/corig_left_arm_v1/README.md` 查看，对应的派端实现见 [Pi 桥接源码](../../Pi/corig_left_arm_v1/h7_debug_bridge.py)。[CoRig 重补调试](../corig_gravity_tuning/README.md)记录 ROS 适配、实机规划、采样和参数导出入口。
- [Roll 轴重补调试](../corig_roll_gravity_tuning/README.md)用于重点补采 Roll 轴，沿用准备姿态、显式启动和停稳拟合流程。双向接近行程以实际准备角的整条碰撞检查结果为准。
- [Pitch 轴重补调试](../corig_pitch_gravity_tuning/README.md)补采 Pitch1、Pitch2 正向和 Pitch3 双向大角度。Pitch1 扫角前先展开 Pitch2，准备和执行规划均检查台架地面。台架布置改变时重新核对地面高度。
- [从臂力矩观测](../corig_torque_observer/arm_torque_observer.crpj)可独立勾选闭环、重力、摩擦、惯量，应用后读取 H7 实际回执。曲线可分别查看四项、总输出与实测。分项的单位和限幅口径见[输出选择协议](../../docs/usb_communication.md#动力学分项与输出选择)。
- [重补薄弱区采样](../corig_pitch1_roll1_gravity_sampling/README.md)按被测轴区分肘角和背景姿态。按实测夹爪开度做碰撞检查，逐角度原子保存正反向样本。核验续采时用另一有效开度重新准备，检查已完成点保留且只安排余点。
- 重补拟合和验证数据在上位机侧处理。准备姿态停稳后由「开始自动采样」显式启动。记录双向各自的实测角和力矩，保留原始停稳样本和留出姿态。补采大角度时同时回放小角度数据，核对更新对已覆盖姿态的影响。
- Windows 已安装的串口调试工具位于 `D:\Software\Apps\COMTool`，登录桌面有「COMTool 从臂调试」快捷方式。旧 COMTool-x 工程说明可在仓库根用 `git show 3406f62:SlaveArm/tools/comtoolx/README.md` 查看。泰山派服务和部署归 [Pi 分区](../../Pi/.agent/README.md)。
- 静态称重使用七轴关节侧反馈力矩；空夹和 400 g 用于标定，800 g 单独验证。按独立取放统计次数，保留原始窗口、会话和姿态偏差。预设误差超过 0.01 rad 只提示，反馈中断满 500 ms 清除当前读数。

- 七轴惯量和摩擦辨识使用空夹动态轨迹。重力项以实测重补为基线。逐程指定速度、加速度比例，交由独立 ROS 规划器从实测关节状态做碰撞检查和定时。单独标记转场、训练和留出验证数据。
- 把运动许可与样本质量分开。起动前检查使能、归零、停稳保持、驱动反馈和 ROS 就绪；运动期间沿用控制链的故障和失联保护。用设备时间对齐实测角、速度、关节力矩、夹爪电机反馈和已应用目标。个别重复或缺帧按时间戳标记，求导时跨间隙的样本对剔除；姿态轻微偏差和称重力矩一致性不作为动态采集的否决条件。
- 按动作段保存尝试和原始反馈。只有该段各程执行成功且均收到可用动态反馈才标记完成。中断保留部分记录，恢复时经 ROS 回到首个未完成段起点，由操作者显式续采。验收需分别核对故障后的历史、重开工程后的进度及留出段隔离。

- CoRig 的 Python 工作者用标准输入接收运行请求。后台启动 WSL 离线规划子进程时显式传 `stdin=DEVNULL`；实机 ROS 子进程用独立管道管理生命周期。复验时从运行界面触发规划，等到结果返回，再检查节点仍在推进且没有执行超时。

### CoRig 工程打包与校验

Windows 安装目录是 `D:\Software\Apps\CoRig-u`，API 客户端为其中的 `CoRig-cli.exe`。重打包采样工程时，用独立的 CoRig 实例和独立 `--data-dir`。现有 [薄弱区构建入口](../corig_pitch1_roll1_gravity_sampling/build_project.py)接受 `--cli`、`--data-dir` 和 `--python`，用 `project.save` 将插件嵌入工程。现场版 Python 路径可由该实例的 `app.state` 核对。复验时用同一实例调用 `project.open`、`project.validate`，确认 `valid`；工程与实例插件版本冲突时，在 `project.open` 的 `plugin_selections` 中为对应插件选择 `project`，检查工程实际内嵌的版本。运行态故障还要从实际界面触发受影响的功能。

### 单臂 ROS 与阻抗仿真

Windows 的 WSL 发行版为 `Ubuntu-24.04-E`，使用 ROS 2 Jazzy。打开单臂规划和 RViz 的 PowerShell 入口为 `wsl.exe -d Ubuntu-24.04-E -- bash /home/xuyan/workspace/vr_right_arm_ws/scripts/start_right_arm.sh`。实测补偿回放在独立工作区运行：

```bash
cd ~/workspace/right_arm_impedance_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select right_arm_impedance_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run right_arm_impedance_sim sweep --output "$PWD/results"
ros2 run right_arm_impedance_sim dynamics_replay
```

`sweep` 检查静态平衡，`dynamics_replay` 默认回放独立第 13 段；需要其他数据时传 `--samples` 和 `--output`。离线运行节点时使用独立 `ROS_DOMAIN_ID`，并设置 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。数据准备与固件同源检查见[实测数据分区](../../data/.agent/README.md)。

空间阻抗的交互入口为 Windows PowerShell 的 `wsl.exe -d Ubuntu-24.04-E -u xuyan -- bash /home/xuyan/workspace/right_arm_impedance_ws/run_cartesian.sh`。验收时在 Windows 前台最大化 RViz，拖动夹爪和连杆，松开后确认外力归零。用连续运动时模型区域的可见画面变化核对流畅度。若 WSL 内画面更新而桌面冻结，检查 Weston 的共享内存 I/O 错误和 `use_gfxredir`。确认可中断 WSL 任务后，从 Windows 关闭 WSL 并从登录桌面冷启动，复查 `use_gfxredir = 1` 和实际窗口。

- [实机 VR](../corig_cartesian_impedance/README.md)回归要在 Grip 换手后复查 Menu 校准目标和松手预览，分别检查目标受阻后匹配 STOP 回执再撤回、实测起点碰撞时停止。五个采集适配器共享 [h7_control_common.py](../h7_control_common.py)，加载 ROS 接口后对各 ros_adapter 目录运行[轨迹回执回放](../../tests/test_ros_trajectory_receipts.py)。

## 当前工作

- [夹持称重](../corig_payload_weighing/README.md)三个姿态均已记录空夹、400 g、800 g，并保存了标定。归档正式标定在 8 次独立 800 g 取放中有 2 次通过、6 次力矩不一致。[逐次结果](../../data/analysis/weighing_validation.csv)可按试次复核。项目说明中 8 次低可信对应另一套离线静力学候选算法。称重精度仍待验证。

## 本轮验收

- 2026-12-03，独立空间阻抗仿真通过 18 个工况。桌面实测两片夹爪和两段连杆均可鼠标施力、松手卸力。2 N 恒力下把刚度从 200 调到 400 N/m，实测位移从 10.12 mm 降到 5.00 mm。最大化窗口连续 10 s 采到 575 次画面变化，变化间隔中位数 17.3 ms，P95 为 26.0 ms，用户确认流畅。验收证据随独立工程包保存在 `results/cartesian_validation.json` 和 `results/desktop_interaction.json`。

- 2026-12-03，[重补薄弱区](../corig_pitch1_roll1_gravity_sampling/README.md)已采得 74 对记录并归档，参见[复算报告](../../data/analysis/report.md)。

- 2026-12-03 核对，[七轴动态采集](../corig_dynamics_capture/README.md)的实机矩阵 13 段已采齐。台架模型的 24 程离线规划、断点恢复和实机八通道读取均已有验证记录。摩擦和局部惯量已进入 [H7 动力学补偿实现](../../User/Algorithm/Arm/arm_dynamics_compensation.c)，板端运行范围和实机核验见 [H7 分区](../../User/.agent/README.md)。

- 2026-12-02，用户确认单臂 VR 控制工程验证通过。工程已在全新 CoRig 实例打开；ROS 单臂仿真通过校准、规划、跟随、夹爪、超时脱离及碰撞停机检查，碰撞时仅向右手柄发出震动请求。详见[验证范围](../corig_right_arm_vr/README.md#验证范围)。

- 2026-12-01，Roll 专项采集 8 对停稳样本，Pitch 专项采集 12 对，其中 4 对用于留出复算。用户确认本轮验收完成。
