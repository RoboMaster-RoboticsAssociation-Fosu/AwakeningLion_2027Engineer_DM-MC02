"""Supervise only the ROS launch owned by a CoRig runtime stdin pipe."""
import os
import select
import signal
import subprocess
import sys
import time


def main():
    stopping = False

    def request_stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGHUP, request_stop)
    launch = subprocess.Popen(sys.argv[1:], stdin=subprocess.DEVNULL, start_new_session=True)
    try:
        while not stopping and launch.poll() is None:
            readable, _, _ = select.select([0], [], [], .15)
            if readable and not os.read(0, 4096):
                break
    finally:
        # The ROS launch parent can exit before its children under WSL.
        # Signal the dedicated process group even if the parent already exited.
        for sig, grace in ((signal.SIGINT, 4.), (signal.SIGTERM, 2.), (signal.SIGKILL, .5)):
            try:
                os.killpg(launch.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline:
                launch.poll()
                try:
                    os.killpg(launch.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(.05)
        launch.wait()
    return launch.returncode


if __name__ == '__main__':
    sys.exit(main())
