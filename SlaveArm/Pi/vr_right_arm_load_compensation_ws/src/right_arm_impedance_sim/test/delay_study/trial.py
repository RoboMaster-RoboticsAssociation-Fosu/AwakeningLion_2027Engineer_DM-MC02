"""Run one reproducible actuator trial with a frozen reference or a sustained wrench."""
import argparse
import json
import tempfile
from pathlib import Path
from zipfile import ZipFile

from replay_control import Arm, DIRECTIONS, run

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("mode", choices=["force", "replay"])
parser.add_argument("pose", type=int, choices=range(1, 7))
parser.add_argument("axis", choices=[*DIRECTIONS, "diag", "oblique"])
parser.add_argument("sign", type=int, choices=[-1, 1])
parser.add_argument("mass", type=float, choices=[0., .4])
parser.add_argument("--pack", type=Path, required=True)
parser.add_argument("--reference-set", choices=["matched", "transport"], default="matched")
args = parser.parse_args()
case = [args.pose, args.axis, args.sign, args.mass]
cfg = dict(case=case, mode="force" if args.mode == "force" else "motion", rtt=80., estimate=True, control="blend")
if args.mode == "force" and args.axis not in DIRECTIONS:
    parser.error("Choose a tested wrench axis: " + ", ".join(DIRECTIONS))
with tempfile.TemporaryDirectory() as temp:
    if args.mode == "replay":
        member = f"paths/{args.reference_set}_" + "_".join(map(str, case)) + ".json"
        with ZipFile(args.pack) as pack:
            if member not in pack.namelist():
                parser.error("The selected pose and direction have no recorded path")
            path = Path(temp) / "reference.json"
            path.write_bytes(pack.read(member))
            cfg["path"] = str(path)
    print(json.dumps(run(Arm(), cfg), indent=2))
