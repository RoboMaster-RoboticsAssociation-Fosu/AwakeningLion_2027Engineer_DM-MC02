"""Build the actual Stepper driver with board HAL headers and run host tests."""
from pathlib import Path
import argparse
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET


def main():
    module = Path(__file__).resolve().parent.parent
    root = module.parents[2]
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=root / "Chassis/build/stepper_tests")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    compiler = shutil.which("gcc")
    if compiler is None:
        raise RuntimeError("A native GCC compiler is required")
    project = root / "Chassis/MDK-ARM/CtrlBoard-H7_IMU.uvprojx"
    controls = ET.parse(project).find(".//TargetArmAds/Cads/VariousControls")
    command = [compiler, "-std=c99", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
               "-D__ARM_FP=4", "-Wno-attributes", "-Wno-int-to-pointer-cast",
               "-Wno-pointer-to-int-cast", "-ffunction-sections", "-fdata-sections"]
    command.extend("-D" + value for value in controls.findtext("Define").split(","))
    for include in controls.findtext("IncludePath").split(";"):
        command.extend(["-isystem", str((project.parent / include).resolve())])
    binary = args.output / ("test_stepper.exe" if os.name == "nt" else "test_stepper")
    command.extend(["-I", str(module), str(module / "tests/test_stepper.c"),
                    str(module / "Stepper_Motor.c"), "-Wl,--gc-sections", "-lm", "-o", str(binary)])
    subprocess.run(command, check=True)
    subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
