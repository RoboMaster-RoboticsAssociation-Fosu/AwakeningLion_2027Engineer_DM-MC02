"""SlaveArm 的 JSON 单项调参命令；曲线解析直接使用 COMTool 原版实现。"""

import json
import math
import struct


JOINTS = ("yaw", "pitch1", "roll1", "pitch2", "roll2", "pitch3", "roll3", "grip")
PARAMETERS = ("target_rad", "kp", "kd")
CHANNELS = tuple(
    f"arm.{joint}.{field}"
    for joint in JOINTS
    for field in ("feedback_rad", "applied_target_rad")
)


def _float32(value: object) -> float:
    """拒绝字符串、布尔、非有限及 binary32 无法表示的数值。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("数值必须是 JSON number")
    try:
        original = float(value)
        narrowed = struct.unpack("<f", struct.pack("<f", original))[0]
    except (OverflowError, struct.error) as exc:
        raise ValueError("数值超出 float32") from exc
    if not math.isfinite(narrowed) or (original != 0 and narrowed == 0):
        raise ValueError("数值必须是可表示的有限 float32")
    return narrowed


def parameter_range(joint: str, parameter: str) -> tuple[float, float]:
    """返回当前驱动的协议编码范围，不引入机械关节限位。"""
    if joint not in JOINTS or parameter not in PARAMETERS:
        raise ValueError("不支持的轴或参数")
    if parameter == "target_rad":
        maximum = 12.57 if joint in ("roll3", "grip") else 12.5
        return -maximum, maximum
    return (0.0, 500.0) if parameter == "kp" else (0.0, 5.0)


def encode_command(joint: str, parameter: str, value: object) -> bytes:
    """只编码八轴的 24 个可写项；返回一个 JSON 对象加一个真实 LF。"""
    lower, upper = parameter_range(joint, parameter)
    narrowed = _float32(value)
    # 用原始有限值判量程，避免 float32 舍入把端点 12.57 显成越界。
    if not lower <= float(value) <= upper:
        raise ValueError(f"协议范围为 {lower:g}～{upper:g}")
    command = {"type": "set", "name": f"arm.{joint}.{parameter}", "value": narrowed}
    return (json.dumps(command, separators=(",", ":"), allow_nan=False) + "\n").encode("ascii")
