"""Basic host checks of the actual input phase controller and Stepper driver."""
from pathlib import Path
import argparse
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET


def main():
    board = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=board / "build/basic_tests")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    compiler = shutil.which("gcc")
    if compiler is None:
        raise RuntimeError("A native GCC compiler is required")
    project = board / "MDK-ARM/CtrlBoard-H7_IMU.uvprojx"
    controls = ET.parse(project).find(".//TargetArmAds/Cads/VariousControls")
    command = [compiler, "-std=c99", "-O1", "-Wall", "-Wextra", "-Werror",
               "-D__ARM_FP=4", "-Wno-attributes", "-Wno-int-to-pointer-cast",
               "-Wno-pointer-to-int-cast", "-ffunction-sections", "-fdata-sections"]
    command.extend("-D" + value for value in controls.findtext("Define").split(","))
    for include in controls.findtext("IncludePath").split(";"):
        command.extend(["-isystem", str((project.parent / include).resolve())])
    binary = args.output / ("test_input.exe" if os.name == "nt" else "test_input")
    command.extend([str(board / "tests/test_input_phases.c"), "-Wl,--gc-sections", "-o", str(binary)])
    subprocess.run(command, check=True)
    subprocess.run([str(binary)], check=True)
    subprocess.run([sys.executable, str(board.parent / "Shared/Devices/Stepper_Motor/tests/run_tests.py"),
                    "--output", str(args.output / "stepper")], check=True)


if __name__ == "__main__":
    main()
