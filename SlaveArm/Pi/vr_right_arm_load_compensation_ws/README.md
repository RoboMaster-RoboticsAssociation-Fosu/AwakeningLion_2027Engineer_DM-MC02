# 单臂 VR 与末端负载补偿

此工作区从原单臂 VR 工作区复制。负载补偿入口复用原来的 CoRig/SteamVR 输入、逆解、碰撞检查和轨迹生成。七轴位姿参考交给模拟 H7 的位置闭环，仿真动力学发布实际关节状态。末端控制和保持时允许调整冗余姿态，回零和关节角指令走普通位置环。附加力矩与驱动的实际输出分别记录。

## 实机

从 CoRig 打开固件项目的 `SlaveArm/tools/corig_cartesian_impedance/arm_cartesian_impedance.crpj`，运行后点「打开 ROS」。实机桌面入口是 `scripts/start_load_compensation_hardware.sh`。它显示 H7 实测模型，并将 RViz 的操作转给泰山派。CoRig 同时为单臂 VR 建立本机 SSH 转发。

泰山派通过 corig-right-arm-resident.service 常驻运行 [start_right_arm_pi.sh](scripts/start_right_arm_pi.sh)，由 [pi_hardware.launch.py](src/right_arm_impedance_sim/launch/pi_hardware.launch.py) 启动规划、位置适配和显示链。取得 H7 本次授权后接管，默认关闭冗余调姿。

实机位置模式使用 H7 本地位置 PID。以下负载补偿仿真、计算测速与历史回放分开记录，不能据此判断实机启用了附加力矩。

## 仿真构建和启动

```bash
cd ~/workspace/vr_right_arm_load_compensation_ws
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python scripts/generate_load_qp.py
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base log/right_arm build \
  --build-base build/right_arm --install-base install/right_arm \
  --packages-select arm_v2_cat_description arm_v2_cat_interfaces arm_v2_cat_vr right_arm_impedance_sim \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
bash scripts/start_load_compensation.sh
```

在 Windows 沿用「单臂 VR 控制」工程，连接已经启动的场景。VR 入口仍为本机 TCP 18792。只用 RViz 时可传 `enable_vr_tcp:=false`。无界面运行用 `rviz:=false gui:=false`。用相同内环作对照时，额外传 `position_drive:=position`。

## 模型与证据

- 模拟 H7 沿用普通 MIT 位置增益、传动比例、CAN 更新节拍和实测拟合的重力及动力学源码。空载惯量与链路抖动按仿真配置。旧 Xacro 的连杆惯性数据只随原模型文件保留，负载补偿仿真读取独立的几何和实测拟合模型。
- `native/load_control.cpp` 从 TCP 位姿和速度误差求即时纠偏，用有抗饱和回算的持续补偿抵消恒力，按各轴力矩余量解 OSQP。姿态优化按持续补偿方向评估连续出力和最吃力轴的利用率。沿冗余方向移动的每个候选由逆解投影回同一目标，并用原 FCL 模型检查路径。
- `/impedance_sim/dynamic_result` 报告 TCP 位姿误差、驱动保持、附加力矩、姿态偏移和出力余量。ROS `/joint_states` 来自动态仿真。

```bash
source install/right_arm/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/install/right_arm/right_arm_impedance_sim/lib/right_arm_impedance_sim:${PYTHONPATH:-}"
mkdir -p results
.venv/bin/python src/right_arm_impedance_sim/test/compare_load_compensation.py \
  --quick --output results/quick.json
```

ROS/VR 回放用 `scripts/verify_load_compensation.py`。在本工作区启动无界面仿真后，以相同 ROS 域和 CycloneDDS 环境运行。

2026-12-08 的 [矩阵结果](results/matrix_final.json)覆盖三种姿态、空夹和 400 g、双向推压、腕部力矩和往返拖动，共 108 次。8 N 推压时，普通位置环与完整方案的稳态末端偏移中位数分别为 38.34 mm 和 0.125 mm，卸力反向过冲分别为 5.77 mm 和 6.73 mm。加入姿态优化后，相对仅补偿的方案，24 组施力中有 9 组最重载电机的负载率下降。[ROS/VR 回放](results/vr_smoke.json)覆盖回零、Menu、Grip、夹爪和碰撞中止。结果来自 WSL 仿真。
# 独立右臂仿真工程

模型包含七个关节、两片夹指、TCP、显示网格、FCL 碰撞几何和基座安装位姿。七个主关节初始角均为 0 rad，两片夹指各为 +15°。仿真和独立规划器均沿用这些初始值。

启动后可使用右臂控制窗口、RViz 的七个关节环、末端目标和规划面板。七轴几何 IK、OMPL、FCL 和 Ruckig 负责规划。ROS 域为 75。VR 接收端监听 WSL 的 127.0.0.1:18792，读取现有 schema 2 帧的 right 输入。启动链使用 ros2_control GenericSystem。

「右臂控制」窗口提供 0–100% 夹爪开度和两片夹指的实测平均值。0% 全闭，100% 全开。与右臂阻抗仿真一起使用时，从同级 `right_arm_impedance_ws/run_cartesian.sh` 启动。此入口连接同一规划器、Qt 控制窗口和 VR 手柄，使用阻抗仿真的实际关节反馈和可取放的 400 g 能量单元。

## WSL 构建和启动

在本工作区根目录运行：

```sh
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base log/right_arm build \
  --build-base build/right_arm --install-base install/right_arm \
  --packages-select arm_v2_cat_description arm_v2_cat_interfaces arm_v2_cat_vr \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
bash scripts/start_right_arm.sh
```

启动时可以传入 rviz:=false gui:=false 运行无界面版本。

## 验证

在另一个终端进入本工作区并配置同一 ROS 域。两套回归分别从新启动的仿真开始，面板回归需要右臂窗口和关节环节点运行。

```sh
source /opt/ros/jazzy/setup.bash
source install/right_arm/setup.bash
export ROS_DOMAIN_ID=75 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export CYCLONEDDS_URI="file://$(ros2 pkg prefix --share arm_v2_cat_vr)/config/local_cyclonedds.xml"
python3 scripts/verify_collision_routes.py
python3 scripts/verify_right_arm_standalone.py
python3 scripts/verify_right_arm_panels.py
```

## External joint controller

The default launch starts the standalone simulator, original Qt control panel and RViz rings.
An external controller can opt in using `external_control:=true` and publish measured
`sensor_msgs/msg/JointState` on `/joint_states` in model joint names. For the
ready and still signals publish `std_msgs/msg/UInt8` on `/right_arm/transport_ready`
(bit 0 ready, bit 1 stationary). Publish the controller's current seven-axis hold target on
`/right_arm/held_joint_targets` as `sensor_msgs/msg/JointState` while stationary.
The controller receives timed seven-axis
`trajectory_msgs/msg/JointTrajectoryPoint` messages on `/right_arm/joint_reference`.
Positions and velocities follow the model's seven-joint chain order. Time starts at
zero for each move and advances in the subsequent points. An empty point signals stop.
The controller owns its own receive watchdog, actuator limits and stop behavior.
`external_speed_scale` sets the motion scale for the external controller.

The physical H7 position adapter also publishes bit 2 during a healthy reference
stop handoff and toggles bit 3 when fresh H7 feedback confirms that STOP. After
an unsuccessful live tool solve, the planner drops the failed target, stops
its active stream and keeps the tool selected. The next edit can arrive during
the handoff. It starts a new stream using the applied hold after acknowledgement,
independently of the measured stillness bit. Release the planner and the H7 ROS
adapter together.

`display_joint_states` optionally remaps robot_state_publisher only. Planning and
execution always use the measured `/joint_states` topic.
## 实机 VR 受阻与恢复

成功回位校准时，记录手柄位姿、实测末端位姿和校准方向。Menu 始终使用这组映射，按下时锁定目标，执行期间移动手柄不会重定向。即使按住 Grip 点击 Menu，也使用校准映射。Grip 每次按下都以当时的手柄和实测末端为相对跟随起点。RViz 箭头在跟随时显示 Grip 目标，松开后恢复 Menu 目标。

同一 VR 会话内，换手、受阻撤回、H7 重新授权或回位失败都保留原校准。成功再次回位会更新映射。新 VR 会话或规划器重启后需要重新校准。移动 VR 追踪原点后也应重新校准。

回位和 Menu 先对最近关节目标生成定时直线路径，并逐段做 FCL 检查。直线受阻才用全部候选做 OMPL 绕行，绕行搜索预算仍为 1 秒。连续腕轴按距离起点最近的一圈处理。回位成功后才更新校准，首次校准失败时仍需重新校准。

实机位置控制中，Grip 的下一步受阻时先停止本段并保留手柄跟随。继续握住 Grip，向回移动或反向转动手柄。收到停止确认和新的保持位置后，从保持位置重新检查撤回动作。松开 Grip 或丢失追踪会取消这次跟随。实测起点已碰撞时停止并退出跟随，不自动脱困。

## 离线路线检查

构建后运行 `ros2 run arm_v2_cat_vr right_arm_plan MODEL_DIR --check-routes`。默认模型目录为 `$(ros2 pkg prefix --share arm_v2_cat_vr)/model`。标准输入接受 JSON，`joints` 指定七轴和两片夹指的起始关节角（rad），`routes` 中每条路线从同一起点出发，每个路点按七轴链顺序排列。`obstacles` 可传入场景障碍物。返回的 JSON 按输入顺序列出 `valid`，拒绝时包含从 0 开始的 `segment` 和原因。起点无效时命令返回非零退出码。

底座、七段活动连杆和两片夹指均使用规则包络进行碰撞检查，共 114 个盒体和 94 个圆柱。Link6 的十二边形端盖按 CAD 零件 054 用六个盒体覆盖，保留 Link4 与 Link6 的自碰撞检查。仿真和离线规划均使用这套几何。RViz 使用独立的显示网格。

在工作区根目录运行 `python3 scripts/verify_envelope_surface.py` 可用 NumPy 和 SciPy 逐面复核导出的包络。

## C++ 计算核心与泰山派复测

负载误差计算、持续力矩状态、力矩分配和冗余调姿都使用 `src/right_arm_impedance_sim/native/load_control.cpp`。WSL 的 ROS 仿真通过 `pi_load_control` 绑定复用这个核心。派端独立的 `bench_pi_load_cpp` 直接链接核心、生成的 OSQP C 求解器、实测动力学 C 源码及原规划器的 FCL。

首次构建或改 QP 维数时，在工作区运行 `.venv/bin/python scripts/generate_load_qp.py`。这一步生成 `dependencies/load_qp`，只在构建时需要 Python OSQP。构建 ARM64 程序时将生成目录与源码一起带到 Pi，并用板端 CMake 构建。独立工程的 CMake 入口为 `src/right_arm_impedance_sim/native`，`LOAD_OSQP_GENERATED` 和 `RIGHT_ARM_PLANNER_SOURCE_DIR` 可指向已经同步的目录。

- 回放计算测速用 `bench_pi_load_cpp config/impedance.yaml motion_validation.csv 2500`。加上原规划器的模型目录作为最后一个参数后，另开 C++ 线程测 FCL 调姿，同时以 5 ms 周期回放快速环。
- 当前 H7 反馈的只读测速用 `bench_pi_load_cpp config/impedance.yaml --shadow 250`。只读模式不发送力矩，测得的耗时不含 USB/CAN 链路。
- Python 参考结果保存在 `results/pi_native_comparison.json` 和 `results/pi_paced_worker.json`。C++ 版仿真回归使用 `results/cpp_quick.json`、`results/cpp_vr.json` 与 `results/cpp_matrix.json`。

泰山派实测记录见 [2500 帧快速环](results/pi_cpp_fast.json)、[4000 帧与 FCL 并发](results/pi_cpp_worker.json) 和 [250 帧真实反馈只读计算](results/pi_cpp_shadow.json)。快速环 P99 分别为 0.377、0.536、0.046 ms。FCL 并发回放的计算帧均低于 5 ms，按计划出帧时有 2 次晚于期限。该测试确认本机计算和调度表现，未验证附加力矩下发。
