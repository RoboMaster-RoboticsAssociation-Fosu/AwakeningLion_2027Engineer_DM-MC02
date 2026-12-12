"""Plan, stage or apply scoped updates to the right arm from Windows."""

import argparse
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import shlex
import subprocess
import tarfile
import time


BRIDGE = "corig-arm-bridge.service"
RESIDENT = "corig-right-arm-resident.service"
CONFIGURE = r"""
set -eo pipefail
cd "$1"
source /opt/ros/jazzy/setup.bash
source install/right_arm/local_setup.bash
stage="$PWD/verify/host-toolchain/cmake"
cmake -S src/arm_v2_cat_vr -B "$stage" -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=OFF -DCMAKE_EXPORT_COMPILE_COMMANDS=ON >&2
python3 - "$stage" <<'PY'
import hashlib, json, subprocess, sys
from pathlib import Path
stage = Path(sys.argv[1])
files = ('src/arm_v2_cat_vr/CMakeLists.txt', 'planner/CMakeLists.txt')
print(json.dumps({
    'release': str(Path.cwd()),
    'abi': hashlib.sha256(subprocess.check_output(
        ['dpkg-query', '-W', '-f=${Package}:${Architecture}=${Version}\n'])).hexdigest(),
    'cmake_inputs': {name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in files},
    'compile_commands': json.loads((stage / 'compile_commands.json').read_text()),
    'link': (stage / 'CMakeFiles/right_arm.dir/link.txt').read_text(),
}))
PY
"""
ABI_HASH = "dpkg-query -W '-f=${Package}:${Architecture}=${Version}\n' | sha256sum"

INSTALL = r"""
set -euo pipefail
cd "$1"
stage="$2"
bridge="$3"
resident="$4"
exec 9>"$PWD/verify/pi-release.lock"
flock -n 9
sha256sum --check --status "$stage/installed.sha256" || {
    echo 'Installed payload changed since staging. Run the release again.' >&2
    exit 1
}
if [[ -x "$stage/install/right_arm/arm_v2_cat_vr/lib/arm_v2_cat_vr/right_arm" ]]; then
    (
        set +u
        source /opt/ros/jazzy/setup.bash
        source install/right_arm/setup.bash
        check=$(ldd "$stage/install/right_arm/arm_v2_cat_vr/lib/arm_v2_cat_vr/right_arm")
        if [[ "$check" == *'not found'* ]]; then printf '%s\n' "$check" >&2; exit 1; fi
    )
fi
python3 - <<'PY'
import json
from urllib.request import urlopen
with urlopen('http://127.0.0.1:8080/api/arm', timeout=2) as response:
    data = json.load(response)
feedback = data.get('feedback') or {}
if (not data.get('usb_feedback_live') or feedback.get('flags', 1) & 1
        or (feedback.get('host_load') or {}).get('epoch')
        or (feedback.get('cartesian') or {}).get('epoch')):
    raise SystemExit('Release requires live, disabled H7 feedback and no active selection')
PY
units=()
[[ "$bridge" != 1 ]] || units+=(corig-arm-bridge.service)
[[ "$resident" != 1 ]] || units+=(corig-right-arm-resident.service)
files=()
while IFS= read -r file; do
    files+=("$file")
    install -D -p -m "$(stat -c '%a' "$file")" "$file" "$stage/previous/$file"
done <"$stage/manifest"
rollback() {
    trap - ERR
    set +e
    echo "Installation failed; restoring $stage/previous" >&2
    sudo -n systemctl stop "${units[@]}"
    for file in "${files[@]}"; do cp -p "$stage/previous/$file" "$file"; done
    sudo -n systemctl start "${units[@]}"
    exit 1
}
trap rollback ERR
sudo -n systemctl stop "${units[@]}"
for file in "${files[@]}"; do
    install -m "$(stat -c '%a' "$stage/previous/$file")" "$stage/$file" "$file"
    cmp "$stage/$file" "$file"
done
sudo -n systemctl start "${units[@]}"
python3 - <<'PY'
import json, subprocess, time
from urllib.request import urlopen
deadline = time.monotonic() + 32
before = None
while time.monotonic() < deadline:
    try:
        with urlopen('http://127.0.0.1:8080/api/arm', timeout=1) as response:
            data = json.load(response)
        feedback = data.get('feedback') or {}
        sample = feedback.get('session'), feedback.get('time_ms')
        listening = subprocess.check_output(['ss', '-lHtn'], text=True)
        if (data.get('usb_feedback_live') and sample[0] and before
                and sample[0] == before[0] and sample[1] != before[1]
                and '127.0.0.1:18792' in listening and '127.0.0.1:18794' in listening):
            print(f'USB session {sample[0]} advanced to {sample[1]} ms. Both ROS listeners are online.')
            break
        before = sample
    except (OSError, ValueError):
        pass
    time.sleep(.2)
else:
    raise SystemExit('USB feedback or the resident ROS listeners did not recover')
PY
systemctl is-active corig-arm-bridge.service
systemctl is-active corig-right-arm-resident.service
trap - ERR
"""


class Release:
    """Execute deployment commands only through the board's trusted SSH identity."""

    def __init__(self, args):
        self.args = args
        self.ssh = [str(Path(os.environ["WINDIR"]) / "System32/OpenSSH/ssh.exe"),
                    "-o", f"HostKeyAlias={args.host_key_alias}", "-o", "StrictHostKeyChecking=yes",
                    "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", args.pi]
        self.wsl = ["wsl", "-d", args.distro, "--exec"]
        status = self.remote(
            f"systemctl show -p WorkingDirectory --value {RESIDENT} {BRIDGE}"
        ).decode()
        locations = [line for line in status.splitlines() if line]
        if len(locations) != 2:
            raise ValueError(f"Unexpected systemd release directories: {locations!r}")
        self.release = PurePosixPath(locations[0])
        if not self.release.is_absolute() or PurePosixPath(locations[1]) != self.release / "install/bridge":
            raise ValueError(f"Unexpected systemd release directories: {locations!r}")
        home = subprocess.check_output([*self.wsl, "printenv", "HOME"], text=True).strip()
        self.cache = PurePosixPath(home) / ".cache/corig-arm-build"

    def remote(self, script, payload=None):
        return subprocess.check_output([*self.ssh, script], input=payload)

    def linux(self, *args):
        return subprocess.check_output([*self.wsl, *map(str, args)])

    def prepare(self):
        recipe = self.remote("bash -s -- " + shlex.quote(str(self.release)), CONFIGURE.encode())
        config = json.loads(recipe)
        self.linux("mkdir", "-p", self.cache)
        root = self.linux("mktemp", "-d", self.cache / "pi-abi.XXXXXXXX").decode().strip()
        packages = self.release.relative_to("/") / "install/right_arm"
        directories = ["usr/include", "usr/lib/aarch64-linux-gnu", "opt/ros/jazzy", "lib",
                       "usr/lib/ld-linux-aarch64.so.1", packages / "arm_v2_cat_interfaces",
                       packages / "arm_v2_cat_description"]
        command = shlex.join(["tar", "-I", "gzip -1", "-C", "/", "-cf", "-", *map(str, directories)])
        with subprocess.Popen([*self.ssh, command], stdout=subprocess.PIPE) as download:
            with subprocess.Popen([*self.wsl, "tar", "xzf", "-", "-C", root], stdin=download.stdout) as extract:
                download.stdout.close()
                extraction = extract.wait()
            if download.wait() or extraction:
                raise RuntimeError("The Pi ABI snapshot did not transfer completely")
        if self.remote(ABI_HASH).decode().split()[0] != config["abi"]:
            raise RuntimeError("Pi libraries changed during the transfer. Prepare a new snapshot.")
        subprocess.run([*self.wsl, "tee", f"{root}/recipe.json"], input=recipe,
                       stdout=subprocess.DEVNULL, check=True)
        pointer = PurePosixPath(root) / "pi-abi.path"
        subprocess.run([*self.wsl, "tee", str(pointer)],
                       input=(root + "\n").encode(), stdout=subprocess.DEVNULL, check=True)
        self.linux("mv", "-f", pointer, self.cache / "pi-abi.path")
        print(f"Prepared Pi ABI snapshot {root}")

    def planner(self):
        root = self.linux("cat", self.cache / "pi-abi.path").decode().strip()
        recipe = json.loads(self.linux("cat", PurePosixPath(root) / "recipe.json"))
        if (str(self.release) != recipe["release"] or
                self.remote(ABI_HASH).decode().split()[0] != recipe["abi"]):
            raise RuntimeError("Pi release or package versions changed. Run prepare again.")
        helper = self.linux("wslpath", "-a", Path(__file__).with_name("cross_right_arm.py")).decode().strip()
        directory = self.cache / "planner"
        started = time.monotonic()
        toolchain = self.cache / "toolchain/root"
        compiler = toolchain / "usr/bin/aarch64-linux-gnu-g++-13"
        if subprocess.run([*self.wsl, "test", "-x", str(compiler)]).returncode:
            toolchain = PurePosixPath("/")
        subprocess.run([*self.wsl, "flock", str(self.cache / "planner.lock"),
                        "python3", helper, "--workspace", self.args.workspace,
                        "--abi", root, "--toolchain", str(toolchain),
                        "--output", str(directory), "--jobs", str(self.args.jobs)], check=True)
        print(f"WSL planner build: {time.monotonic() - started:.2f} s", flush=True)
        return self.linux("cat", directory / "right_arm")

    def payload(self):
        args = self.args
        files = {}
        python_scopes = args.bridge or args.ros or not args.planner
        if args.bridge or (python_scopes and not args.ros):
            root = Path(__file__).resolve().parent / "arm_bridge"
            for name in ("scripts/h7_debug_bridge.py", "scripts/h7_protocol.py", "scripts/h7_web_remote.py",
                         "scripts/impedance_session.py", "web/remote.html"):
                files[f"install/bridge/{name}"] = (root / name).read_bytes()
        if args.ros or (python_scopes and not args.bridge):
            package = PurePosixPath(args.workspace) / "src/right_arm_impedance_sim"
            prefix = "install/right_arm/right_arm_impedance_sim"
            for name in ("h7_host_control", "h7_control_common.py", "h7_feedback_health.py", "h7_observer.py",
                         "display_link", "operator_sync"):
                files[f"{prefix}/lib/right_arm_impedance_sim/{name}"] = self.linux("cat", package / "scripts" / name)
            files[f"{prefix}/share/right_arm_impedance_sim/launch/pi_hardware.launch.py"] = self.linux(
                "cat", package / "launch/pi_hardware.launch.py")
        if args.planner:
            files["install/right_arm/arm_v2_cat_vr/lib/arm_v2_cat_vr/right_arm"] = self.planner()
            # The planner loads its collision solids at startup. Stage and roll
            # back the matching URDF with the executable in the same transaction.
            files["install/right_arm/arm_v2_cat_vr/share/arm_v2_cat_vr/model/right.urdf"] = self.linux(
                "cat", PurePosixPath(args.workspace) / "planner/model/right.urdf")
        return files

    def update(self):
        files = self.payload()
        output = self.remote("cd " + shlex.quote(str(self.release)) + " && sha256sum -- "
                             + " ".join(map(shlex.quote, files))).decode()
        installed = dict((name, value) for value, name in (line.split(maxsplit=1) for line in output.splitlines()))
        changed = {path: content for path, content in files.items()
                   if installed.get(path) != hashlib.sha256(content).hexdigest()}
        if not changed:
            print("Installed payloads match. No transfer or restart needed.")
            return
        for name in changed:
            print(name)
        if self.args.action == "check":
            return

        for name, content in changed.items():
            if name.endswith(".py") or content.startswith((b"#!/usr/bin/env python3", b"#!/usr/bin/python3")):
                compile(content, name, "exec")

        stage = self.remote("mktemp -d " + shlex.quote(str(self.release / "verify/release.XXXXXXXX"))).decode().strip()
        buffer = io.BytesIO()
        payload = dict(changed, manifest=("\n".join(changed) + "\n").encode())
        payload["installed.sha256"] = "".join(f"{installed[name]}  {name}\n" for name in changed).encode()
        with tarfile.open(fileobj=buffer, mode="w") as archive:
            for name, content in payload.items():
                item = tarfile.TarInfo(name)
                item.size = len(content)
                item.mode = 0o755 if name.endswith("/right_arm") else 0o644
                archive.addfile(item, io.BytesIO(content))
        self.remote("tar xf - -C " + shlex.quote(stage), buffer.getvalue())
        print(f"Staged in {stage}")
        if self.args.action == "apply":
            bridge = any(path.startswith("install/bridge/") for path in changed)
            resident = any(path.startswith("install/right_arm/") for path in changed)
            command = shlex.join(["bash", "-s", "--", str(self.release), stage,
                                  str(int(bridge)), str(int(resident))])
            print(self.remote(command, INSTALL.encode()).decode())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "check", "stage", "apply"))
    parser.add_argument("--pi", default="xuyan@10.42.0.1")
    parser.add_argument("--host-key-alias", default="192.168.137.55")
    parser.add_argument("--distro", default="Ubuntu-24.04-E")
    parser.add_argument("--workspace", default="/home/xuyan/workspace/vr_right_arm_load_compensation_ws")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--bridge", action="store_true", help="Include Python USB bridge and remote web files")
    parser.add_argument("--ros", action="store_true", help="Include Pi ROS scripts and launch file")
    parser.add_argument("--planner", action="store_true", help="Include the ARM64 planner and its collision URDF")
    args = parser.parse_args()
    release = Release(args)
    if args.action == "prepare":
        release.prepare()
    else:
        release.update()


if __name__ == "__main__":
    main()
