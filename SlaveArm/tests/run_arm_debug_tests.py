"""Compile the real ArmTask and both vendor drivers; replace only CAN/RTOS boundaries."""
from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def main():
    """Run independent-axis, ownership and driver-limit regressions with GCC and Clang."""
    board = Path(__file__).resolve().parents[1]
    shared = board.parent / 'Shared'
    controls = ET.parse(board / 'MDK-ARM/CtrlBoard-H7_IMU.uvprojx').find(
        './/TargetArmAds/Cads/VariousControls')
    flags = ['-std=c99', '-O1', '-ffunction-sections', '-fdata-sections',
             '-Wno-attributes', '-Wno-int-to-pointer-cast', '-Wno-pointer-to-int-cast',
             '-D__ARM_FP=4']
    flags += ['-D' + item for item in controls.findtext('Define').split(',')]
    for include in controls.findtext('IncludePath').split(';'):
        flags += ['-isystem', str((board / 'MDK-ARM' / include).resolve())]
    strict = ['-Wall', '-Wextra', '-Wconversion', '-Wshadow', '-Wundef', '-Werror', '-pedantic']
    gcc, clang = shutil.which('gcc'), shutil.which('clang')
    if not gcc or not clang:
        raise RuntimeError('GCC and Clang are required')
    target = []
    if os.name == 'nt':
        gnu_root = Path(gcc).resolve().parent.parent
        libgcc = Path(subprocess.check_output([gcc, '-print-libgcc-file-name'], text=True).strip())
        target = ['--target=x86_64-w64-windows-gnu', '--sysroot=' + str(gnu_root),
                  '-B' + str(gnu_root / 'bin'), '-L' + str(libgcc.parent)]
    sources = [board / 'tests/test_arm_debug_configuration.c',
               shared / 'Devices/DM_Motor/DM_Motor.c', shared / 'Devices/RS05_Motor/RS05_Motor.c',
               board / 'User/Algorithm/Arm/arm_gripper.c',
               board / 'User/Algorithm/Arm/arm_dynamics_compensation.c',
               board / 'User/APP/arm_fault_system.c',
               shared / 'Protocol/ArmUsb/arm_usb_messages.c',
               shared / 'Protocol/BoardLink/board_link_protocol.c',
               shared / 'Algorithm/CRC/CRC.c',
               shared / 'Algorithm/PID/pid.c',
               shared / 'Protocol/DebugLink/debug_link_protocol.c']
    with tempfile.TemporaryDirectory(prefix='arm_debug_configuration_') as directory:
        output = Path(directory)
        for name, compiler, platform in [('gcc', gcc, []), ('clang', clang, target)]:
            for mode in ('ARM_INPUT_SOURCE_DEBUG_LINK', 'ARM_INPUT_SOURCE_APPLICATION'):
                objects = []
                for index, source in enumerate(sources):
                    obj = output / f'{name}_{mode}_{index}.o'
                    objects.append(str(obj))
                    # Preserve the unchanged DM driver's legacy warning baseline.
                    warnings = ['-Wall', '-Wextra'] if index == 1 else strict
                    compile_platform = [item for item in platform if not item.startswith('-L')]
                    subprocess.run([compiler, *compile_platform, *flags, *warnings,
                                    '-DARM_INPUT_SOURCE=' + mode,
                                    '-c', str(source), '-o', str(obj)], check=True)
                binary = output / (name + mode + ('.exe' if os.name == 'nt' else ''))
                subprocess.run([compiler, *platform, *objects, '-Wl,--gc-sections', '-lm',
                                '-o', str(binary)], check=True)
                print(name + ': ' + mode, flush=True)
                subprocess.run([str(binary), *sys.argv[1:]], check=True)


if __name__ == '__main__':
    main()
