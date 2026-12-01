"""Strict GCC/Clang tests of the production gripper algorithm, without hardware IO."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile


def main():
    """Compile fresh binaries and stop on the first compilation or behavior failure."""
    board = Path(__file__).resolve().parents[1]
    algorithm = board / 'User/Algorithm/Arm'
    gcc, clang = shutil.which('gcc'), shutil.which('clang')
    if not gcc or not clang:
        raise RuntimeError('GCC and Clang are required')
    platform = []
    if os.name == 'nt':
        root = Path(gcc).resolve().parent.parent
        lib = Path(subprocess.check_output([gcc, '-print-libgcc-file-name'], text=True).strip())
        platform = ['--target=x86_64-w64-windows-gnu', '--sysroot=' + str(root),
                    '-B' + str(root / 'bin'), '-L' + str(lib.parent)]
    flags = ['-std=c99', '-Wall', '-Wextra', '-Wconversion', '-Wshadow', '-Wundef', '-Werror', '-pedantic']
    with tempfile.TemporaryDirectory(prefix='arm_gripper_') as directory:
        for name, compiler, target in [('gcc', gcc, []), ('clang', clang, platform)]:
            binary = Path(directory) / (name + ('.exe' if os.name == 'nt' else ''))
            subprocess.run([compiler, *target, *flags, '-I', str(algorithm), '-I', str(board.parent / 'Shared/Protocol/Fault'),
                str(board / 'tests/test_arm_gripper.c'), str(algorithm / 'arm_gripper.c'),
                '-lm', '-o', str(binary)], check=True)
            print(name, flush=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    main()
