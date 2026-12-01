"""Strict C99 USB regression with real production bodies and pure Python client tests.

The native hardware boundary is defined in test_arm_usb.c. Production includes
are omitted only in ignored generated excerpts; actual firmware is built with Keil.
"""
from pathlib import Path
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET


def main():
    """Build fresh GCC/Clang binaries and stop immediately on any failed step."""
    board = Path(__file__).resolve().parents[1]
    root = board.parent
    output = board / 'build/arm_usb/tests'
    output.mkdir(parents=True, exist_ok=True)
    for relative, name in [('User/APP/arm_usb_system.c', 'arm_usb_system_production.inc'),
                           ('User/Bsp/bsp_usb.c', 'bsp_usb_production.inc')]:
        source = (board / relative).read_text(encoding='utf-8')
        source = re.sub(r'^#include[^\n]*\n', '', source, flags=re.MULTILINE)
        (output / name).write_text(source, encoding='utf-8')

    flags = ['-std=c99', '-O1', '-Wall', '-Wextra', '-Wconversion', '-Wshadow',
             '-Wundef', '-Werror', '-pedantic', '-D__ARM_FP=4',
             '-Wno-attributes', '-Wno-int-to-pointer-cast', '-Wno-pointer-to-int-cast']
    controls = ET.parse(board / 'MDK-ARM/CtrlBoard-H7_IMU.uvprojx').find('.//TargetArmAds/Cads/VariousControls')
    flags += ['-D' + item for item in controls.findtext('Define').split(',')]
    for include in controls.findtext('IncludePath').split(';'):
        flags += ['-isystem', str((board / 'MDK-ARM' / include).resolve())]
    for relative in ['SlaveArm/User/APP', 'SlaveArm/User/Bsp', 'Shared/Protocol/BoardLink', 'Shared/Algorithm/CRC']:
        flags += ['-I', str(root / relative)]
    flags += ['-I', str(output)]
    flags += ['-I', str(board / 'User/Algorithm/Arm')]
    flags += ['-DRS05_MOTOR_TORQUE_MAX=5.5f']
    sources = [str(board / 'tests/test_arm_usb.c'),
               str(board / 'User/APP/arm_fault_system.c'),
               str(root / 'Shared/Protocol/ArmUsb/arm_usb_messages.c'),
               str(root / 'Shared/Protocol/BoardLink/board_link_protocol.c'),
               str(root / 'Shared/Algorithm/CRC/CRC.c')]
    gcc, clang = shutil.which('gcc'), shutil.which('clang')
    if not gcc or not clang:
        raise RuntimeError('Both GCC and Clang are required')
    clang_flags = []
    if os.name == 'nt':
        gnu_root = Path(gcc).resolve().parent.parent
        libgcc = Path(subprocess.check_output([gcc, '-print-libgcc-file-name'], text=True).strip())
        clang_flags = ['--target=x86_64-w64-windows-gnu', '--sysroot=' + str(gnu_root),
                       '-B' + str(gnu_root / 'bin'), '-L' + str(libgcc.parent)]
    for name, compiler, platform in [('gcc', gcc, []), ('clang', clang, clang_flags)]:
        for raw in (0, 1):
            binary = output / (f'test_usb_{name}_{raw}' + ('.exe' if os.name == 'nt' else ''))
            print(f'{name}: real USB production bodies/codecs, raw view={raw}', flush=True)
            subprocess.run([compiler, *platform, *flags, '-DARM_DEBUG_RAW_MOTOR_VIEW=' + str(raw),
                            *sources, '-lm', '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
    subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-s', str(board / 'tests'),
                    '-p', 'test_arm_usb_client.py', '-v'], check=True)


if __name__ == '__main__':
    main()
