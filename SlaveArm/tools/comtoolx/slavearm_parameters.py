"""SlaveArm 的 JSON 调参和逐轴标零；显式操作才发送，主机写入不代表电机执行。"""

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


def encode_zero_command(joint: str) -> bytes:
    """将所选轴的标零动作编码为既有 JSON set schema，不携带目标或使能修改。"""
    if joint not in JOINTS:
        raise ValueError("不支持的轴")
    command = {"type": "set", "name": f"arm.{joint}.set_zero", "value": 1}
    return (json.dumps(command, separators=(",", ":")) + "\n").encode("ascii")


"""Migrated SlaveArm command panel; host writes never imply firmware execution."""

from PySide6.QtCore import QTimer
from PySide6.QtGui import QDoubleValidator
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QComboBox,
                              QLineEdit, QPushButton, QLabel)

from comtoolx.sdk import Definition, NodeRuntime, Port, WorkbenchError


class SlaveArm(NodeRuntime):
    def __init__(self, node, engine):
        super().__init__(node, engine)
        self.state.update(last_command="", write_result="尚未发送")

    def action(self, name, args):
        if name == "set_parameter":
            data = encode_command(args["joint"], args["parameter"], args["value"])
        elif name == "set_zero":
            data = encode_zero_command(args["joint"])
        elif name == "sync":
            data = b"\n"
        else:
            return super().action(name, args)
        result = self.emit("tx", data).result(timeout=15)
        if result.get("sent") != len(data):
            raise WorkbenchError("命令输出尚未连接到通信发送端口")
        with self.lock:
            self.state.update(last_command=data.decode("ascii").strip() or "LF 同步",
                              write_result="主机写入完成；固件无执行应答")
        return {"command": self.state["last_command"], "write": result,
                "firmware_acknowledged": False}


def parameters_view(runtime, request, properties):
    """Keep explicit per-parameter send and clear drafts when switching joints."""
    widget = QWidget()
    layout = QVBoxLayout(widget)
    joint = QComboBox()
    joint.addItems(JOINTS)
    joint.setCurrentText(runtime.config["joint"])
    joint.setObjectName(f"{runtime.id}.joint")
    layout.addWidget(joint)
    editors = {}
    labels = {"target_rad": "目标角 rad", "kp": "Kp", "kd": "Kd"}
    for parameter in PARAMETERS:
        row = QHBoxLayout()
        row.addWidget(QLabel(labels[parameter]))
        editor = QLineEdit()
        editor.setPlaceholderText("输入后显式发送")
        editor.setObjectName(f"{runtime.id}.{parameter}")
        send = QPushButton("发送")
        send.setObjectName(f"{runtime.id}.send.{parameter}")
        def submit(key=parameter, control=editor):
            try:
                value = float(control.text().strip())
            except ValueError:
                status.setText("未发送：请输入有效数值")
                return
            request("set_parameter", {"joint": joint.currentText(), "parameter": key, "value": value})
        send.clicked.connect(lambda checked=False, fn=submit: fn())
        editor.returnPressed.connect(submit)
        row.addWidget(editor, 1)
        row.addWidget(send)
        layout.addLayout(row)
        editors[parameter] = editor
    note = QLabel("参数仅存 RAM。遥控器仍负责使能/冻结；协议范围不代表机械安全行程。")
    note.setWordWrap(True)
    layout.addWidget(note)
    zero = QPushButton("当前位置设为零点")
    zero.setObjectName(f"{runtime.id}.set_zero")
    zero.setToolTip("仅对所选轴发送一次标零；不检查失能、不暂停运控、不修改目标值")
    zero.clicked.connect(lambda checked=False: request("set_zero", {"joint": joint.currentText()}))
    layout.addWidget(zero)
    sync = QPushButton("发送换行同步接收流")
    sync.setObjectName(f"{runtime.id}.sync")
    sync.clicked.connect(lambda: request("sync", {}))
    layout.addWidget(sync)
    status = QLabel("尚未发送")
    status.setWordWrap(True)
    status.setMinimumHeight(status.fontMetrics().lineSpacing() * 3)
    status.setObjectName(f"{runtime.id}.command_status")
    layout.addWidget(status)
    layout.addStretch()
    def change_joint(name):
        for parameter, editor in editors.items():
            lower, upper = parameter_range(name, parameter)
            editor.clear()
            validator = QDoubleValidator(lower, upper, 8, editor)
            validator.setNotation(QDoubleValidator.Notation.ScientificNotation)
            editor.setValidator(validator)
            editor.setToolTip(f"驱动协议范围 {lower:g}～{upper:g}")
    joint.currentTextChanged.connect(change_joint)
    change_joint(joint.currentText())
    def refresh():
        state = runtime.snapshot()
        status.setText(state["error"] or state["write_result"] + "\n" + state["last_command"])
    timer = QTimer(widget)
    timer.timeout.connect(refresh)
    timer.start(200)
    widget.refresh_from_runtime = refresh
    return widget


def register(registry):
    registry.register(Definition("slavearm.parameters", "从臂单项调参", "工程插件",
        "八轴 target_rad/kp/kd 调参及单次标零；保留 float32 与驱动编码范围校验",
        (Port("tx", "JSON 命令", "out", "bytes"),),
        {"joint": {"type": "string", "default": "yaw", "choices": list(JOINTS)}},
        SlaveArm, {"parameters": parameters_view},
        {"set_parameter": {"description": "joint/parameter/value 单项调参"},
         "set_zero": {"description": "joint：将所选轴当前位置设为零点，单次发送"},
         "sync": {"description": "只发送 LF 恢复固件行边界"}}))
