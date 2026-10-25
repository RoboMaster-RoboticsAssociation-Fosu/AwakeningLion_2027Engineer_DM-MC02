"""COMTool 3.4.1 外部插件：原版串口及原生命名曲线，加调参输入和颜色设置。

不修改 COMTool 文件；RX 线程仅发布字节信号，解析、历史及 Qt 控件由 UI 线程持有。
"""

from functools import partial
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QBrush, QDoubleValidator
from PyQt5.QtWidgets import (
    QCheckBox, QColorDialog, QComboBox, QDoubleSpinBox, QFormLayout, QHBoxLayout,
    QLabel, QLineEdit, QPushButton, QSplitter, QTreeWidget, QTreeWidgetItem,
    QVBoxLayout, QWidget,
)
import pyqtgraph as pg
from COMTool.conn.base import ConnectionStatus
from COMTool.plugins.base import Plugin_Base
from COMTool.plugins.graph_widgets import Graph_Plot

from debug_link_comtool_protocol import CHANNELS, JOINTS, PARAMETERS, encode_command, parameter_range


COLORS = (
    "#38bdf8", "#fb923c", "#4ade80", "#f472b6", "#a78bfa", "#facc15",
    "#2dd4bf", "#f87171", "#818cf8", "#e879f9", "#a3e635", "#fda4af",
    "#22d3ee", "#c084fc", "#fdba74", "#e2e8f0",
)
HISTORY_POINTS = 10000


class Plugin(Plugin_Base):
    """原版 COMTool 的插件生命周期入口，连接管理仍由宿主完成。"""

    id = "slavearm_debug_link"
    name = "从臂调试"
    help = "原生 $name,time,value 曲线；同图 16 路，目标/Kp/Kd 单项发送。"
    received = pyqtSignal(bytes)
    transmitted = pyqtSignal(bool, str, str)

    def onInit(self, config):
        """只持久化显示配置，不保存/自动发送上次调参值。"""
        super().onInit(config)
        config.setdefault("plot", {"xRange": 10.0, "xRangeEnable": True})
        config.setdefault("colors", dict(zip(CHANNELS, COLORS)))
        config.setdefault("visible", dict.fromkeys(CHANNELS, True))
        self.last_time_ms = None
        self.last_received = None
        self.paused = False
        self.last_command = ""
        self.received.connect(self.consume_bytes, Qt.QueuedConnection)
        self.transmitted.connect(self.show_transmit_result, Qt.QueuedConnection)

    def onWidgetMain(self, parent):
        """一个完整模式只创建一个原生 Graph_Plot；右侧为通道和数值输入。"""
        root = QWidget(parent)
        self.root = root
        layout = QVBoxLayout(root)
        self.telemetry_status = QLabel("等待 H7 数据 · ARM_CONTROL_ANGLES · 16 路")
        layout.addWidget(self.telemetry_status)

        toolbar = QHBoxLayout()
        self.pause_button = QPushButton("暂停波形")
        self.pause_button.setCheckable(True)
        self.pause_button.toggled.connect(self.set_paused)
        clear = QPushButton("清空波形")
        clear.clicked.connect(self.clear_plot)
        auto_y = QPushButton("适应幅值")
        self.follow = QCheckBox("跟随最新")
        self.follow.setChecked(self.config["plot"]["xRangeEnable"])
        self.follow.toggled.connect(lambda enabled: self.chart.setEnableRange(enabled))
        self.window_seconds = QDoubleSpinBox()
        self.window_seconds.setRange(0.1, 600.0)
        self.window_seconds.setDecimals(1)
        self.window_seconds.setSuffix(" s")
        self.window_seconds.setValue(self.config["plot"]["xRange"])
        self.window_seconds.valueChanged.connect(lambda seconds: self.chart.setRange(str(seconds)))
        for widget in (self.pause_button, clear, auto_y, self.follow, self.window_seconds):
            toolbar.addWidget(widget)
        toolbar.addStretch()
        layout.addLayout(toolbar)

        split = QSplitter(Qt.Horizontal)
        self.chart = Graph_Plot(config=self.config["plot"])
        # 该页固定使用原生 ASCII 命名协议；隐藏删图和二进制协议设置控件。
        # 通过组合复用原版绘图实现，不改变安装目录内的任何上游源码。
        for index in range(self.chart.layout.count()):
            item = self.chart.layout.itemAt(index)
            if item.widget() is not self.chart.plotWin:
                item.widget().hide()
        self.chart.plotWin.setBackground("#111827")
        self.chart.p.setLabel("bottom", "MCU 时间", units="s")
        self.chart.p.setLabel("left", "角度", units="rad")
        self.chart.p.showGrid(x=True, y=True, alpha=0.25)
        self.chart.p.legend.hide()  # 通道区同时承担图例、数值及颜色设置，避免 16 行遮挡波形。
        self.chart.p.getViewBox().sigRangeChangedManually.connect(lambda axes: self.follow.setChecked(False))
        auto_y.clicked.connect(lambda: self.chart.p.enableAutoRange(axis="y", enable=True))
        split.addWidget(self.chart)

        side = QWidget()
        side_layout = QVBoxLayout(side)
        side_layout.addWidget(QLabel("通道：勾选显隐；双击颜色格改色"))
        self.channels = QTreeWidget()
        self.channels.setHeaderLabels(["变量", "当前 rad", "颜色"])
        self.channels.setRootIsDecorated(False)
        self.channel_items = {}
        for name in CHANNELS:
            item = QTreeWidgetItem([name.removeprefix("arm."), "—", "■"])
            item.setData(0, Qt.UserRole, name)
            item.setToolTip(0, name)
            item.setCheckState(0, Qt.Checked if self.config["visible"][name] else Qt.Unchecked)
            color = QColor(self.config["colors"][name])
            if not color.isValid():
                color = QColor(COLORS[CHANNELS.index(name)])
                self.config["colors"][name] = color.name()
            item.setForeground(2, QBrush(color))
            self.channels.addTopLevelItem(item)
            self.channel_items[name] = item
        self.channels.setColumnWidth(0, 235)
        self.channels.setColumnWidth(1, 90)
        self.channels.setColumnWidth(2, 45)
        self.channels.itemChanged.connect(self.change_visibility)
        self.channels.itemDoubleClicked.connect(self.pick_color)
        side_layout.addWidget(self.channels, 1)

        form = QFormLayout()
        self.joint = QComboBox()
        self.joint.addItems(JOINTS)
        self.joint.currentTextChanged.connect(self.change_joint)
        form.addRow("调参轴", self.joint)
        self.editors = {}
        self.send_buttons = {}
        for parameter, label in zip(PARAMETERS, ("目标角 rad", "Kp", "Kd")):
            row = QWidget()
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(0, 0, 0, 0)
            editor = QLineEdit()
            editor.setPlaceholderText("输入后单独发送")
            editor.returnPressed.connect(partial(self.send_parameter, parameter))
            button = QPushButton("发送")
            button.setEnabled(False)
            button.clicked.connect(partial(self.send_parameter, parameter))
            row_layout.addWidget(editor, 1)
            row_layout.addWidget(button)
            self.editors[parameter] = editor
            self.send_buttons[parameter] = button
            form.addRow(label, row)
        side_layout.addLayout(form)
        self.change_joint(self.joint.currentText())
        note = QLabel("遥控器仍负责使能/冻结；参数仅存 RAM。\nKp/Kd 无回读；曲线目标为驱动实际提交值。")
        note.setWordWrap(True)
        side_layout.addWidget(note)
        sync = QPushButton("发送换行同步接收流")
        sync.setEnabled(False)
        sync.clicked.connect(self.send_sync)
        self.sync_button = sync
        side_layout.addWidget(sync)
        self.command_status = QLabel("尚未发送配置")
        self.command_status.setWordWrap(True)
        self.command_status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        side_layout.addWidget(self.command_status)
        split.addWidget(side)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 0)
        split.setSizes([850, 390])
        layout.addWidget(split, 1)
        self.timer = QTimer(root)
        self.timer.timeout.connect(self.refresh_status)
        self.timer.start(500)
        self.clear_plot()
        QTimer.singleShot(0, self.prepare_window)
        return root

    def prepare_window(self):
        """为原版连接栏保留可读宽度，剩余空间分给模式波形，启动时适配屏幕。"""
        host_split = self.root.parentWidget()
        if isinstance(host_split, QSplitter) and host_split.count() >= 2:
            host_split.widget(0).setMinimumWidth(290)
            host_split.setStretchFactor(0, 0)
            host_split.setStretchFactor(1, 1)
            host_split.setSizes([290, 1100])
        self.root.window().showMaximized()

    def clear_plot(self):
        """清空观测历史，同时恢复已保存的曲线颜色。"""
        self.chart.clear()
        self.chart.colors.update(self.config["colors"])

    def set_paused(self, paused):
        """暂停只冻结画面；原版解析及有界历史缓存继续接收数据。"""
        self.paused = paused
        self.chart.blockSignals(paused)
        if not paused:
            self.chart.update(self.chart.data)
        self.pause_button.setText("继续波形" if paused else "暂停波形")

    def change_visibility(self, item, column):
        """按完整名称切换可见性并保存，尚未出现的数据也能预先选择。"""
        if column != 0:
            return
        name = item.data(0, Qt.UserRole)
        visible = item.checkState(0) == Qt.Checked
        self.config["visible"][name] = visible
        if name in self.chart.curves:
            self.chart.curves[name].setVisible(visible)

    def pick_color(self, item, column):
        """只有颜色格打开标准颜色对话框；取消不改变原配置。"""
        if column != 2:
            return
        name = item.data(0, Qt.UserRole)
        color = QColorDialog.getColor(QColor(self.config["colors"][name]), self.channels, name)
        if color.isValid():
            self.apply_color(name, color)

    def apply_color(self, name, color):
        """同时更新图例、已有曲线和持久配置，新数据沿用同一颜色。"""
        self.config["colors"][name] = color.name()
        self.chart.colors[name] = color.name()
        self.channel_items[name].setForeground(2, QBrush(color))
        if name in self.chart.curves:
            self.chart.curves[name].setPen(pg.mkPen(color=color, width=2))

    def change_joint(self, joint):
        """切轴清空输入，防止将上一轴的草稿误发给新轴。"""
        for parameter, editor in self.editors.items():
            editor.clear()
            lower, upper = parameter_range(joint, parameter)
            validator = QDoubleValidator(lower, upper, 8, editor)
            validator.setNotation(QDoubleValidator.ScientificNotation)
            editor.setValidator(validator)
            editor.setToolTip(f"{joint}.{parameter} · 驱动协议范围 {lower:g}～{upper:g}")

    def send_parameter(self, parameter, checked=False):
        """仅显式点击/回车发送一个参数；空值、断线或越界请求不进入发送队列。"""
        if not self.isConnected():
            self.command_status.setText("未发送：请先选择 H7 串口并连接")
            return
        try:
            value = float(self.editors[parameter].text().strip())
            payload = encode_command(self.joint.currentText(), parameter, value)
        except (ValueError, OverflowError) as exc:
            self.command_status.setText(f"未发送：{exc}")
            return
        self.last_command = payload.decode("ascii").strip()
        self.command_status.setText("已交给串口队列，等待写入\n" + self.last_command)
        self.send(payload, callback=partial(self.send_finished, self.last_command))

    def send_sync(self):
        """串口出错后可显式发送 LF 恢复固件行边界，不改变电机参数。"""
        if self.isConnected():
            self.last_command = "LF 同步"
            self.send(b"\n", callback=partial(self.send_finished, self.last_command))

    def send_finished(self, command, ok, message, length, path):
        """宿主发送线程回调通过信号更新 UI，不把写入成功称为执行确认。"""
        self.transmitted.emit(ok, message, command)

    def show_transmit_result(self, ok, message, command):
        """显示传输边界，固件本版没有设置请求的执行应答。"""
        prefix = "串口已写入；固件无执行应答" if ok else "串口写入失败：" + message
        self.command_status.setText(prefix + "\n" + command)

    def onConnChanged(self, status, message):
        """连接切换丢弃半帧和旧曲线；重连不自动下发草稿。"""
        super().onConnChanged(status, message)
        self.chart.rawData = b""
        self.last_time_ms = None
        self.last_received = None
        for item in self.channel_items.values():
            item.setText(1, "—")
        connected = status == ConnectionStatus.CONNECTED
        for button in self.send_buttons.values():
            button.setEnabled(connected)
        self.sync_button.setEnabled(connected)
        if connected:
            self.clear_plot()
        else:
            # COMTool 的发送队列属于当前插件页；清掉断线前未发送项，避免重连回放。
            owner = getattr(self.send, "__self__", None)
            if owner is not None and hasattr(owner, "dataToSend"):
                owner.dataToSend.clear()
            self.command_status.setText("连接已断开；不会自动发送配置")
        self.refresh_status()

    def onReceived(self, data):
        """串口线程只投递原始字节，所有解析和显示状态归 UI 线程。"""
        self.received.emit(bytes(data))

    def consume_bytes(self, data):
        """直接调用原版 ASCII 流解析/绘图，不再实现另一套接收协议。"""
        previous = {name: len(history["x"]) for name, history in self.chart.data.items()}
        self.chart.onData(data)
        updated = False
        for name, history in self.chart.data.items():
            if len(history["x"]) > previous.get(name, 0):
                updated = True
            if len(history["x"]) > HISTORY_POINTS:
                del history["x"][:-HISTORY_POINTS]
                del history["y"][:-HISTORY_POINTS]
            if name in self.channel_items:
                self.channel_items[name].setText(1, f'{history["y"][-1]:.6g}')
            if name in self.chart.curves:
                self.chart.curves[name].setVisible(self.config["visible"].get(name, True))
        if updated:
            self.last_received = time.monotonic()
            self.last_time_ms = round(max(h["x"][-1] for h in self.chart.data.values()) * 1000)
        # 原版解析器等待完整行；单行在本工程最多约 100 字节，异常流有界清理。
        if len(self.chart.rawData) > 4096:
            self.chart.rawData = b""
        self.refresh_status()

    def refresh_status(self):
        """区分串口连接、最近收到的数据和历史值，不推断八个电机在线。"""
        if self.last_received is None:
            message = ("串口已连接，等待 H7 数据" if self.isConnected() else "串口未连接，等待 H7")
            message += " · ARM_CONTROL_ANGLES · 16 路"
        else:
            age = time.monotonic() - self.last_received
            message = f"MCU {self.last_time_ms / 1000:.3f} s · {len(self.chart.data)} 路已解析"
            if age > 2 or not self.isConnected():
                message += f" · 当前显示历史值（{age:.1f} s 未更新）"
        self.telemetry_status.setText(message)
