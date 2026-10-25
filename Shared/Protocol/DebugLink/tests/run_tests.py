"""Verify real C99 COMTool upload encoding and unchanged JSON set decoding."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile


def main():
    """Use fresh temporary binaries and stop immediately after any failed step."""
    protocol = Path(__file__).resolve().parents[1]
    gcc, clang = shutil.which('gcc'), shutil.which('clang')
    node = shutil.which('node')
    if not gcc or not clang or not node:
        raise RuntimeError('GCC, Clang and Node.js are required')
    flags = ['-std=c99', '-O1', '-Wall', '-Wextra', '-Wconversion', '-Wshadow',
             '-Wundef', '-Werror', '-pedantic', '-I', str(protocol)]
    sources = [str(protocol / 'debug_link_protocol.c'),
               str(protocol / 'tests/test_debug_link.c')]
    clang_flags = []
    if os.name == 'nt':
        gnu_root = Path(gcc).resolve().parent.parent
        libgcc = Path(subprocess.check_output(
            [gcc, '-print-libgcc-file-name'], text=True).strip())
        clang_flags = ['--target=x86_64-w64-windows-gnu', '--sysroot=' + str(gnu_root),
                       '-B' + str(gnu_root / 'bin'), '-L' + str(libgcc.parent)]

    with tempfile.TemporaryDirectory(prefix='debug_link_tests_') as directory:
        output = Path(directory)
        for name, compiler, platform in [('gcc', gcc, []), ('clang', clang, clang_flags)]:
            binary = output / ('test_' + name + ('.exe' if os.name == 'nt' else ''))
            print(name + ': strict C99 production codec', flush=True)
            subprocess.run([compiler, *platform, *flags, *sources,
                            '-lm', '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

            encoded = subprocess.check_output([str(binary), '--emit-data'], text=True)
            script = '''
const fs = require('node:fs');
const assert = require('node:assert/strict');
const lines = fs.readFileSync(0, 'utf8').trim().split(/\\r?\\n/);
assert.deepEqual(lines, ['$arm.yaw.feedback_rad,0.123,0.125',
                         '$arm.yaw.target_rad,0.123,0.25']);
// JSON field order is deliberately different in these two commands.
console.log(JSON.stringify({value: 0.25, name: 'arm.yaw.target_rad', type: 'set'}));
console.log(JSON.stringify({type: 'set', value: -1.5, name: 'arm.pitch1.target_rad'}));
'''
            commands = subprocess.check_output([node, '-e', script], input=encoded, text=True)
            decoded = subprocess.check_output(
                [str(binary), '--decode-stdin'], input=commands, text=True)
            subprocess.run([node, '-e', '''
const fs = require('node:fs');
const assert = require('node:assert/strict');
const decoded = fs.readFileSync(0, 'utf8').trim().split(/\\r?\\n/).map(JSON.parse);
assert.deepEqual(decoded, [
    {name: 'arm.yaw.target_rad', value: 0.25},
    {name: 'arm.pitch1.target_rad', value: -1.5}
]);
console.log('C / JavaScript COMTool upload + JSON set interchange PASS');
'''], input=decoded, text=True, check=True)

        # Compile the public header as C++ without relying on C++ accepting C source.
        header_test = output / 'header.cpp'
        header_test.write_text('#include "debug_link_protocol.h"\n'
                               'int main() { DebugLinkParser_t p = {}; '
                               'return p.used != 0U; }\n', encoding='utf-8')
        subprocess.run([gcc, '-x', 'c++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                        '-pedantic', '-fsyntax-only', '-I', str(protocol),
                        str(header_test)], check=True)
        print('C++ public header PASS', flush=True)


if __name__ == '__main__':
    main()
