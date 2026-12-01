"""Exercise the real COMTool-x plugin/Qt view; only transport is replaced, never hardware IO."""
import importlib.util
import json
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import unittest

from PySide6.QtWidgets import QApplication, QComboBox, QPushButton
from comtoolx.sdk import Registry, WorkbenchError

spec = importlib.util.spec_from_file_location(
    "slavearm_parameters", Path(__file__).resolve().parents[1] / "slavearm_parameters.py")
plugin = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plugin)


class ParametersTest(unittest.TestCase):
    """Check exact per-axis requests, explicit clicks and truthful write failure handling."""

    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        registry = Registry()
        plugin.register(registry)
        self.writes = []
        self.sent = None

        # BEGIN test-only transport: record bytes and return a completed write receipt.
        # Remove with this test; production uses the real graph/serial Future.
        def publish(node, port, data):
            self.assertEqual((node, port), ("parameters", "tx"))
            self.writes.append(data)
            future = Future()
            future.set_result({"sent": len(data) if self.sent is None else self.sent})
            return future
        # END test-only transport.

        engine = SimpleNamespace(running=True, registry=registry, publish=publish)
        self.runtime = plugin.SlaveArm(
            {"id": "parameters", "plugin": "slavearm.parameters", "config": {"joint": "yaw"}}, engine)

    def test_zero_encoding_and_action(self):
        for joint in plugin.JOINTS:
            expected = f'{{"type":"set","name":"arm.{joint}.set_zero","value":1}}\n'.encode()
            self.assertEqual(plugin.encode_zero_command(joint), expected)
            result = self.runtime.action("set_zero", {"joint": joint})
            self.assertEqual(self.writes[-1], expected)
            self.assertFalse(result["firmware_acknowledged"])
        self.assertEqual(len(self.writes), 8)
        with self.assertRaises(ValueError):
            self.runtime.action("set_zero", {"joint": "yaw.kp"})
        before = self.runtime.snapshot()["last_command"]
        self.sent = 0
        with self.assertRaises(WorkbenchError):
            self.runtime.action("set_zero", {"joint": "yaw"})
        self.assertEqual(self.runtime.snapshot()["last_command"], before)

    def test_view_only_sends_on_explicit_click(self):
        requests = []
        widget = plugin.parameters_view(self.runtime, lambda action, args: requests.append((action, args)), {})
        joint = widget.findChild(QComboBox, "parameters.joint")
        button = widget.findChild(QPushButton, "parameters.set_zero")
        self.assertIsNotNone(button)
        self.assertFalse(requests)
        for index, name in enumerate(plugin.JOINTS):
            joint.setCurrentText(name)
            self.assertEqual(len(requests), index)
            button.click()
            self.assertEqual(requests[-1], ("set_zero", {"joint": name}))
        self.assertFalse(self.writes)
        widget.close()

    def test_existing_parameter_encoding(self):
        value = json.loads(plugin.encode_command("pitch1", "kp", 150))
        self.assertEqual(value, {"type": "set", "name": "arm.pitch1.kp", "value": 150.0})


if __name__ == "__main__":
    unittest.main()
