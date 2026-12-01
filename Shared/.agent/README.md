# Shared 公共代码

## 工作要求与经验

- [公共源码库说明](../README.md)记录目录职责、各板引用和 CubeMX 重生成入口。验证范围以各板实际的 Keil 和 EIDE 文件列表为准。
- 电机、遥控和传感器驱动放在 `Devices`。可复用的帧定义和编解码放在 `Protocol`。板端会话、任务交接、外设回调和控制逻辑由相应板工程负责。
- 共享代码改动后，验证实际引用该模块的从臂构建和相关测试。影响底盘时，在主责任务中注明涉及的公共模块及验证项，供底盘维护者接续。

## 子分区

- [设备驱动](../Devices/.agent/README.md)
- [通信协议](../Protocol/.agent/README.md)
- [公共算法](../Algorithm/.agent/README.md)
- [公共工具和工程修复](../tools/.agent/README.md)

## 当前工作

无。
