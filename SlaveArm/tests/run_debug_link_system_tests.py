"""Test real SlaveArm upload bodies and codec for every compiled observation view."""
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile


def main():
    """Verify COMTool lines independently of production name tables for all views."""
    board = Path(__file__).resolve().parents[1]
    shared = board.parent / 'Shared'
    gcc, clang = shutil.which('gcc'), shutil.which('clang')
    if not gcc or not clang:
        raise RuntimeError('GCC and Clang are required')
    clang_flags = []
    if os.name == 'nt':
        gnu_root = Path(gcc).resolve().parent.parent
        libgcc = Path(subprocess.check_output(
            [gcc, '-print-libgcc-file-name'], text=True).strip())
        clang_flags = ['--target=x86_64-w64-windows-gnu', '--sysroot=' + str(gnu_root),
                       '-B' + str(gnu_root / 'bin'), '-L' + str(libgcc.parent)]
    source = (board / 'User/APP/debug_link_system.c').read_text(encoding='utf-8')
    source = re.sub(r'^#include[^\n]*\n', '', source, flags=re.M)
    arm_header = (board / 'User/APP/arm_task.h').read_text(encoding='utf-8')
    public_types = ('ArmEffortReference_t', 'ArmMotionTrip_t', 'ArmJoint_e', 'ArmLocalPose_e', 'ArmTorqueMode_e', 'ArmTaskCommand_t',
                    'ArmJointFeedback_t', 'ArmMotorLinkState_e', 'ArmTaskSnapshot_t')
    declarations = re.findall(r'typedef (?:enum|struct(?:\s+\w+)?)\s*\{[^}]*\}\s*(\w+);', arm_header)
    joint_enum = '\n'.join(match.group(0) for match in re.finditer(
        r'typedef (?:enum|struct(?:\s+\w+)?)\s*\{[^}]*\}\s*(\w+);', arm_header)
        if match.group(1) in public_types)
    assert all(name in declarations for name in public_types)
    joints = ['yaw', 'pitch1', 'roll1', 'pitch2', 'roll2', 'pitch3', 'roll3', 'grip']
    feedback = {f'arm.{name}.feedback_rad': i + 0.125 for i, name in enumerate(joints)}
    expected = {
        'DEFAULT': {
            **feedback, **{f'arm.{name}.applied_target_rad': i + 0.25
                           for i, name in enumerate(joints)}},
        'DEBUG_LINK_VIEW_ARM_JOINT_ANGLES': feedback,
        'DEBUG_LINK_VIEW_ARM_MOTOR_LINK_STATE': {
            f'arm.{name}.link_state': i % 6 for i, name in enumerate(joints)},
        'DEBUG_LINK_VIEW_ARM_CONTROL_ANGLES': {
            **feedback, **{f'arm.{name}.applied_target_rad': i + 0.25
                           for i, name in enumerate(joints)}},
        'DEBUG_LINK_VIEW_REMOTE_INPUT': {
            'remote.ch0': -200, 'remote.ch1': -100, 'remote.ch2': 0,
            'remote.ch3': 100, 'remote.iw': -330},
        'DEBUG_LINK_VIEW_INS_ATTITUDE': {
            'ins.roll_rad': 0.25, 'ins.pitch_rad': -0.5, 'ins.yaw_rad': 1,
            'ins.gyro_x_rad_s': 0.5, 'ins.gyro_y_rad_s': 1.5, 'ins.gyro_z_rad_s': 2.5,
            'ins.accel_x_m_s2': 10.25, 'ins.accel_y_m_s2': 11.25, 'ins.accel_z_m_s2': 12.25},
        'RAW_MOTOR': {**{f'arm.{name}.feedback_rad': i + 10.5 for i, name in enumerate(joints)},
                      **{f'arm.{name}.applied_target_rad': i + 0.25 for i, name in enumerate(joints)}},
        '1': None,
        'DEBUG_LINK_VIEW_COUNT': None,
    }
    flags = ['-std=c99', '-O1', '-Wall', '-Wextra', '-Wconversion', '-Wshadow',
             '-Wundef', '-Werror', '-pedantic']
    for include in [board / 'User/APP', shared / 'Protocol/DebugLink',
                    shared / 'Protocol/BoardLink', shared / 'Devices/Remote_Control']:
        flags += ['-I', str(include)]
    with tempfile.TemporaryDirectory(prefix='debug_link_system_') as directory:
        output = Path(directory)
        (output / 'debug_link_system_production.inc').write_text(source, encoding='utf-8')
        (output / 'arm_joint_enum.inc').write_text('#include "arm_gripper.h"\n#include "arm_fault_system.h"\n' + joint_enum + '\n#ifndef ARM_DEBUG_RAW_MOTOR_VIEW\n#define ARM_DEBUG_RAW_MOTOR_VIEW 0\n#endif\n', encoding='utf-8')
        flags += ['-I', str(board / 'User/Algorithm/Arm')]
        for label, compiler, platform in [('gcc', gcc, []), ('clang', clang, clang_flags)]:
            for index, (view, values) in enumerate(expected.items()):
                binary = output / (f'{label}_{index}' + ('.exe' if os.name == 'nt' else ''))
                subprocess.run([compiler, *platform, *flags, '-I', str(output), '-I', str(shared / 'Protocol/Fault'),
                                '-I', str(board / 'User/APP'),
                    *(['-DARM_DEBUG_RAW_MOTOR_VIEW=1'] if view == 'RAW_MOTOR' else
                      ([] if view == 'DEFAULT' else ['-DDEBUG_LINK_ACTIVE_VIEW=' + view])),
                    str(board / 'tests/test_debug_link_system.c'),
                    str(shared / 'Protocol/DebugLink/debug_link_protocol.c'),
                    '-D__ARM_FP=4', '-I', str(board / 'Core/Inc'),
                    '-isystem', str(shared / 'ThirdParty/FreeRTOS/ARM_CM4F_AC6'),
                    '-isystem', str(shared / 'Middlewares/Third_Party/FreeRTOS/Source/include'),
                    str(board / 'User/APP/arm_fault_system.c'),
                    '-Wl,--wrap=DebugLinkProtocol_EncodeData', '-lm', '-o', str(binary)], check=True)
                text = subprocess.check_output([str(binary)], text=True)
                if values is None:
                    assert text == '', (view, text)
                else:
                    decoded = {}
                    for line in text.splitlines():
                        name, stamp, value = line.split(',')
                        assert name.startswith('$') and stamp == '0.123', (view, line)
                        assert name[1:] not in decoded
                        decoded[name[1:]] = float(value)
                    assert decoded == values, (view, decoded)
                print(f'{label}: {view} mapping/buffer/critical-section PASS', flush=True)


if __name__ == '__main__':
    main()
