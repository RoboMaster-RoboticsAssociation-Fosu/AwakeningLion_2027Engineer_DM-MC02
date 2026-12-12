"""Own the legacy impedance experiment for one H7 mode selection."""
import os
import signal
import subprocess
import time


class ImpedanceSession:
    def __init__(self, entry):
        self.entry = entry
        self.bridge_port = None
        self.child = None
        self.spent = None
        self.stopping = None

    def signal(self, sig):
        """Signal descendants even if the launch process has already exited."""
        try:
            os.killpg(self.child.pid, sig)
            return True
        except ProcessLookupError:
            return False

    def update(self, live, feedback):
        """A missing optional mode frame does not revoke a live selection."""
        if not self.entry:
            return
        now = time.monotonic()
        if self.child and self.child.poll() is not None:
            if not self.signal(0):
                self.child = self.stopping = None
            elif self.stopping is None:
                self.signal(signal.SIGINT)
                self.stopping = now
        if self.stopping is not None:
            if now - self.stopping >= 4:
                self.signal(signal.SIGKILL)
            return
        mode = feedback.get('cartesian') or {}
        key = (feedback.get('session'), mode.get('epoch'))
        released = not live or not feedback.get('flags', 0) & 1
        observed = (all(type(v) is int for v in key) and mode.get('session') == key[0]
                    and mode.get('phase') is not None)
        if self.child:
            if released or key[0] != self.spent[0] or (observed and
                    (key != self.spent or mode['phase'] not in (1, 2))):
                # Let ros2 launch shut down its own nodes once. Escalate to the
                # process group if its parent dies early or takes too long.
                self.child.send_signal(signal.SIGINT)
                self.stopping = now
        elif (not released and observed and mode['phase'] == 1 and key != self.spent
              and feedback.get('sample_fresh') and feedback.get('host_effort')
              and not feedback.get('host_load')):
            self.spent = key
            try:
                env = os.environ.copy()
                if self.bridge_port is not None:
                    env['ARM_IMPEDANCE_IPC_PORT'] = str(self.bridge_port)
                self.child = subprocess.Popen([self.entry, str(key[0]), str(key[1])],
                                              start_new_session=True, stdin=subprocess.DEVNULL, env=env)
            except OSError as exc:
                print(f'上位机控制工程启动失败 {key}: {exc}', flush=True)

    def close(self):
        if self.child is None:
            return
        if self.child.poll() is None:
            self.child.send_signal(signal.SIGINT)
        else:
            self.signal(signal.SIGINT)
        until = time.monotonic() + 4
        while time.monotonic() < until:
            self.child.poll()
            if not self.signal(0):
                break
            time.sleep(.025)
        if self.signal(0):
            self.signal(signal.SIGKILL)
        self.child.wait()
        self.child = None
