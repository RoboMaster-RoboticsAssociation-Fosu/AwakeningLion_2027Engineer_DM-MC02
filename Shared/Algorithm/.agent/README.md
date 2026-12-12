# Shared 公共算法

## 工作要求与经验

- 本分区维护 CRC、PID、FIFO、EKF、Kalman 和 Mahony 等可复用算法。板级控制参数、姿态目标和硬件调度由各板工程维护。从臂专用的重补和夹爪算法在 `SlaveArm/User/Algorithm/Arm`。
- 修改公共算法时，先核对调用方使用的单位、采样周期、初始化状态和边界行为，再按实际引用确定验证范围。
- CRC 改动可从固件仓库根运行 `python SlaveArm/tests/run_usb_tests.py`，验证从臂中实际使用的 CRC 与协议报文。其他算法按受影响的调用链验证。

- FIFO 生产实现的[互斥与边界测试](../FIFO/tests/run_fifo_tests.py)在 Linux 或 WSL 下运行，使用 POSIX 非递归锁，覆盖空满、环绕及 16 位返回长度边界。

## 当前工作

无。
