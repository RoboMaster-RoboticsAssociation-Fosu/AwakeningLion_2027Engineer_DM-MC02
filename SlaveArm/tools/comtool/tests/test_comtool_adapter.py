"""用真实 C codec、原版 COMTool 及 Qt 控件验证互通；不打开任何物理串口。"""

import contextlib
import copy
import io
import json
import logging
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

os.environ["QT_QPA_PLATFORM"] = "offscreen"
SOURCE = Path(__file__).resolve().parents[1]
BOARD = SOURCE.parents[1]
sys.path.insert(0, str(SOURCE))

from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor, QFontDatabase
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from debug_link_comtool_protocol import CHANNELS, JOINTS, PARAMETERS, encode_command, parameter_range
adapter = None


class AdapterTests(unittest.TestCase):
    """只替代发送边界，解析、绘图、Qt 信号及 C 命令解码均使用实际实现。"""

    @classmethod
    def setUpClass(cls):
        global adapter
        cls.directory = tempfile.TemporaryDirectory(prefix="comtool_adapter_")
        cls.output = Path(cls.directory.name)
        cls.original_cwd = Path.cwd()
        os.chdir(cls.output)
        import slavearm_debug_link
        adapter = slavearm_debug_link
        cls.app = QApplication.instance() or QApplication([])
        # The offscreen backend does not enumerate the native Windows font catalog.
        # Register real local fonts for test rendering only; no production font patch.
        for font in ("msyh.ttc", "msyhbd.ttc"):
            path = Path(os.environ.get("WINDIR", r"C:\Windows")) / "Fonts" / font
            if path.exists():
                QFontDatabase.addApplicationFont(str(path))
        protocol = BOARD.parent / "Shared/Protocol/DebugLink"
        names = ",".join(json.dumps(name) for name in CHANNELS)
        harness = cls.output / "interop.c"
        harness.write_text('''/* Test fixture: real codec, no HAL/RTOS or serial replacement. */
#include "debug_link_protocol.h"
#include <stdio.h>
#include <string.h>
int main(int argc, char **argv) {
    static const char *const names[] = {''' + names + '''};
    if (argc == 2 && strcmp(argv[1], "--decode") == 0) {
        DebugLinkParser_t parser = {0}; DebugLinkCommand_t command; int byte;
        while ((byte = getchar()) != EOF) {
            if (DebugLinkProtocol_PushByte(&parser, (uint8_t)byte, &command))
                printf("%s=%.9g\\n", command.name, (double)command.value);
        }
        return 0;
    }
    DebugLinkValue_t values[16]; char output[DEBUG_LINK_DATA_CAPACITY];
    size_t i;
    for (i = 0; i < 16; ++i) { values[i].name = names[i]; values[i].value = (float)i + 0.125f; }
    size_t count = DebugLinkProtocol_EncodeData(values, 16, 12345, output, sizeof(output));
    if (count == 0) return 1;
    return fwrite(output, 1, count, stdout) == count ? 0 : 1;
}
''', encoding="utf-8")
        gcc = shutil.which("gcc")
        if not gcc:
            raise RuntimeError("需要 GCC 编译真实 MCU codec")
        cls.binary = cls.output / "interop.exe"
        subprocess.run([gcc, "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
                        "-I", str(protocol), str(harness), str(protocol / "debug_link_protocol.c"),
                        "-lm", "-o", str(cls.binary)], check=True)
        cls.upload = subprocess.check_output([str(cls.binary)])

    @classmethod
    def tearDownClass(cls):
        logging.shutdown()
        os.chdir(cls.original_cwd)
        cls.directory.cleanup()

    def setUp(self):
        self.plugin = adapter.Plugin()
        self.plugin.onInit({})
        self.plugin.onWidgetStatusBar(None)
        self.plugin.connCallbak = lambda *args: None
        self.connected = False
        self.plugin.isConnected = lambda: self.connected
        self.sent = []
        self.callbacks = []

        def send(data, callback):
            self.sent.append(data)
            self.callbacks.append(callback)

        self.plugin.send = send
        self.widget = self.plugin.onWidgetMain(None)
        self.app.processEvents()
        self.plugin.timer.stop()

    def tearDown(self):
        self.widget.close()
        self.widget.deleteLater()
        self.plugin.deleteLater()
        self.app.processEvents()

    def test_real_c_upload_original_comtool_parser(self):
        # Deliberately change channel order and split every byte across RX callbacks.
        lines = self.upload.splitlines(keepends=True)
        self.assertEqual(len(lines), 16)
        payload = b"".join(reversed(lines))
        with contextlib.redirect_stdout(io.StringIO()):
            for byte in payload:
                self.plugin.onReceived(bytes([byte]))
            self.app.processEvents()
        self.assertEqual(set(self.plugin.chart.curves), set(CHANNELS))
        for index, name in enumerate(CHANNELS):
            self.assertEqual(self.plugin.chart.data[name], {"x": [12.345], "y": [index + 0.125]})
            x, y = self.plugin.chart.curves[name].getData()
            self.assertEqual(x.tolist(), [12.345])
            self.assertEqual(y.tolist(), [index + 0.125])
        self.assertEqual(self.sent, [])

    def test_24_buttons_interoperate_with_real_c_decoder(self):
        self.assertTrue(all(not button.isEnabled() for button in self.plugin.send_buttons.values()))
        self.plugin.send_parameter("kp")
        self.assertEqual(self.sent, [])
        self.connected = True
        self.plugin.onConnChanged(adapter.ConnectionStatus.CONNECTED, "test transport")
        for joint in JOINTS:
            self.plugin.joint.setCurrentText(joint)
            self.assertTrue(all(not editor.text() for editor in self.plugin.editors.values()))
            for parameter, value in zip(PARAMETERS, ("0.25", "10", "0.5")):
                editor = self.plugin.editors[parameter]
                editor.setText(value)
                before = len(self.sent)
                self.app.processEvents()
                self.assertEqual(len(self.sent), before)  # Editing never sends.
                QTest.mouseClick(self.plugin.send_buttons[parameter], Qt.LeftButton)
                self.assertEqual(len(self.sent), before + 1)
                expected = {"type": "set", "name": f"arm.{joint}.{parameter}", "value": float(value)}
                self.assertEqual(json.loads(self.sent[-1]), expected)
        decoded = subprocess.check_output([str(self.binary), "--decode"], input=b"".join(self.sent), text=False)
        self.assertEqual(len(decoded.splitlines()), 24)
        self.assertEqual({line.split(b"=")[0].decode() for line in decoded.splitlines()},
                         {f"arm.{joint}.{parameter}" for joint in JOINTS for parameter in PARAMETERS})
        # Callbacks retain the identity of their own command even with multiple pending writes.
        self.callbacks[0](True, "", len(self.sent[0]), "")
        self.app.processEvents()
        self.assertIn('"name":"arm.yaw.target_rad"', self.plugin.command_status.text())
        self.assertIn("无执行应答", self.plugin.command_status.text())
        self.connected = False
        self.plugin.onConnChanged(adapter.ConnectionStatus.CLOSED, "closed")
        self.assertEqual(len(self.sent), 24)

    def test_invalid_command_boundaries(self):
        for joint in JOINTS:
            for parameter in PARAMETERS:
                lower, upper = parameter_range(joint, parameter)
                for value in (lower, upper):
                    self.assertTrue(encode_command(joint, parameter, value).endswith(b"\n"))
                for value in (lower - 1, upper + 1, float("nan"), float("inf"), True, "0.5"):
                    with self.assertRaises(ValueError):
                        encode_command(joint, parameter, value)
        for joint, parameter in (("other", "kp"), ("yaw", "enable"), ("yaw", "feedback_rad")):
            with self.assertRaises(ValueError):
                encode_command(joint, parameter, 1)

    def test_actual_plot_controls_and_bounded_history(self):
        with contextlib.redirect_stdout(io.StringIO()):
            self.plugin.consume_bytes(self.upload)
        name = CHANNELS[0]
        self.plugin.apply_color(name, QColor("#123abc"))
        self.assertEqual(self.plugin.chart.curves[name].opts["pen"].color().name(), "#123abc")
        self.plugin.channel_items[name].setCheckState(0, Qt.Unchecked)
        self.assertFalse(self.plugin.chart.curves[name].isVisible())
        self.plugin.chart.p.getViewBox().sigRangeChangedManually.emit((True, True))
        self.assertFalse(self.plugin.follow.isChecked())
        self.plugin.window_seconds.setValue(30)
        self.assertEqual(self.plugin.chart.config["xRange"], 30)
        self.plugin.pause_button.setChecked(True)
        self.plugin.consume_bytes(b"$arm.yaw.feedback_rad,12.346,99\n")
        self.assertEqual(self.plugin.chart.curves[name].getData()[1].tolist(), [0.125])
        self.assertEqual(self.plugin.channel_items[name].text(1), "99")
        self.plugin.pause_button.setChecked(False)
        self.assertEqual(self.plugin.chart.curves[name].getData()[1][-1], 99)
        original_limit = adapter.HISTORY_POINTS
        try:
            adapter.HISTORY_POINTS = 3
            self.plugin.consume_bytes(b"$arm.yaw.feedback_rad,13,1\n" * 6)
            self.assertEqual(len(self.plugin.chart.data[name]["x"]), 3)
        finally:
            adapter.HISTORY_POINTS = original_limit
        self.plugin.clear_plot()
        self.assertEqual(self.plugin.chart.data, {})
        self.assertEqual(self.plugin.config["colors"][name], "#123abc")
        self.assertEqual(self.sent, [])

    def test_unmodified_comtool_main_window(self):
        # Instantiate the actual host UI; serial transport remains closed. No simulated
        # telemetry is inserted into the normal launch configuration or actual app session.
        from COMTool import main2, parameters, i18n
        from COMTool.widgets import EventFilter
        original = parameters.Parameters.config
        config = parameters.Parameters()
        config.config = copy.deepcopy(original)
        config["locale"] = "zh_CN"
        config["skin"] = "dark"
        config["pluginsInfo"]["external"] = {adapter.Plugin.id: {"path": str(SOURCE / "slavearm_debug_link.py")}}
        config["items"] = [{"name": "从臂控制角度", "pluginId": adapter.Plugin.id,
                            "config": {"conns": {"currConn": "serial"}, "plugin": {"version": 1}}}]
        config["currItem"] = "从臂控制角度"
        i18n.set_locale("zh_CN")
        window = main2.MainWindow(self.app, EventFilter(), config)
        stylesheet = Path(parameters.dataPath) / "assets/qss/style-dark.qss"
        self.app.setStyleSheet(stylesheet.read_text(encoding="utf-8").replace("$DataPath", parameters.dataPath))
        self.app.processEvents()
        try:
            items = [item for item in window.items if item.plugin.id == adapter.Plugin.id]
            self.assertEqual(len(items), 1)
            self.assertFalse(items[0].plugin.isConnected())
            self.assertEqual(len(items[0].plugin.channel_items), 16)
            window.showNormal()
            window.resize(1500, 900)
            self.app.processEvents()
            preview = os.environ.get("COMTOOL_TEST_PREVIEW")
            if preview:
                if not window.grab().save(preview):
                    raise RuntimeError("Qt 窗口渲染保存失败")
        finally:
            for item in window.items:
                item.onDel()
            window.hide()
            window.deleteLater()


if __name__ == "__main__":
    unittest.main(verbosity=2)
