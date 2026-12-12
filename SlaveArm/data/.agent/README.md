# SlaveArm 实测数据

## 工作要求与经验

- [原始清单](../manifest.json)记录采样来源、归档路径、用途与 SHA-256。按设备、轮次、工况、段号保留来源；历史小角度汇总的精度与逐帧数据分别说明。SQLite 使用在线备份取得一致快照，保留试次主键与标定表。
- [静态重补](../gravity)按专项与历史批次归档。按设备会话和时间戳核重；正反向先在各自实测角求模型值，再等权比较。姿态偏差仅作诊断。原始帧的停稳检查与姿态是否落在标定点分开。
- [动态数据](../motion)按训练、独立验证、转场及中断分类。以完成标记所指的尝试为准，不跨会话、程号、目标或数据断点求导。[称重数据](../weighing)独立保存，区分空夹、400 g 标定和 800 g 验证。
- Windows 复算使用装有 NumPy、SciPy 的 Python。从 `SlaveArm/data/analysis` 运行 [refit.py](../analysis/refit.py) 重建重补参数与逐点残差，再运行 [export_replay.py](../analysis/export_replay.py) 从归档快照生成轨迹和称重回放 CSV。固件源码在 `SlaveArm/User/Algorithm/Arm/arm_dynamics_compensation.{c,h}`，WSL 包副本在 `~/workspace/right_arm_impedance_ws/src/right_arm_impedance_sim/firmware/`。分别比对 C、H 两个文件的 SHA-256，再依照[ROS 构建与回放命令](../../tools/.agent/README.md#单臂-ros-与阻抗仿真)重建安装包。比较编译后的七轴输出与独立拟合的逐点残差，记录最大差异和覆盖姿态。
- 新版模型上线前保留基线和带符号残差。报告改善的目标轴，也记录其他轴或历史姿态的退化；留出点被用来评估设计时注明。

- 改动回放导出后运行 [test_motion_replay_export.py](../../tests/test_motion_replay_export.py)，检查会话、时间或有效位不匹配时只跳过对应样本，写入失败应保留上次导出结果。

## 当前工作

- 2026-12-03 已归档本轮及历次确认的机械臂实测源，完成 [综合分析](../analysis/report.md)。新重补已进入 H7 构建和独立 ROS 仿真。用户反馈整体效果明显改善，低肩角、Roll1 两侧和 Roll2 两种腕姿的空夹台架结果仍待逐项记录；Pi 通信部署见 [Pi 部署记录](../../Pi/.agent/README.md)。
