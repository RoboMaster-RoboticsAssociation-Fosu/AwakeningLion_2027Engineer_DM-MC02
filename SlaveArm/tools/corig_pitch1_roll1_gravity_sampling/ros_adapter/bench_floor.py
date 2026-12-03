"""Add the measured bench floor to the Pitch project's private collision scene."""

from pathlib import Path
import os
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET


# The floor is 120 mm below the base mounting plane. Reserve 30 mm clearance.
FLOOR_TOP_M = -.120 + .030
PACKAGE = 'arm_v2_cat_vr'


def floor_model(source, destination):
    """Keep the installed geometry and add one fixed collision box in world coordinates."""
    model = ET.parse(source / 'right.urdf')
    robot = model.getroot()
    mount = next((joint for joint in robot.findall('joint')
                  if joint.find('child').get('link') == 'right_base_link'), None)
    if mount is None or mount.find('parent').get('link') != 'world':
        raise ValueError('碰撞模型缺少底座到 world 的安装变换')
    mount_origin = mount.find('origin')
    base_z = float(mount_origin.get('xyz', '0 0 0').split()[2])
    floor = ET.SubElement(robot, 'link', name='pitch_bench_floor')
    collision = ET.SubElement(floor, 'collision')
    geometry = ET.SubElement(collision, 'geometry')
    ET.SubElement(geometry, 'box', size='4 4 2')
    joint = ET.SubElement(robot, 'joint', name='pitch_bench_floor_fixed', type='fixed')
    ET.SubElement(joint, 'parent', link='world')
    ET.SubElement(joint, 'child', link='pitch_bench_floor')
    ET.SubElement(joint, 'origin', xyz=f'0 0 {base_z + FLOOR_TOP_M - 1.0:.6f}', rpy='0 0 0')
    destination.mkdir()
    for asset in source.iterdir():
        if asset.name != 'right.urdf':
            (destination / asset.name).symlink_to(asset.resolve(), target_is_directory=asset.is_dir())
    model.write(destination / 'right.urdf', encoding='utf-8', xml_declaration=True)


def main():
    mode, *args = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix='pitch_floor_') as temporary:
        directory = Path(temporary)
        if mode == 'check':
            planner, source = map(Path, args)
            model = directory / 'model'
            floor_model(source, model)
            return subprocess.call([planner, model, '--check-routes'])
        if mode != 'launch':
            raise ValueError(f'Unknown bench-floor mode: {mode}')

        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        prefix = Path(get_package_prefix(PACKAGE))
        original = Path(get_package_share_directory(PACKAGE))
        share = directory / 'share' / PACKAGE
        share.mkdir(parents=True)
        for asset in original.iterdir():
            if asset.name != 'model':
                (share / asset.name).symlink_to(asset.resolve(), target_is_directory=asset.is_dir())
        floor_model(original / 'model', share / 'model')
        (directory / 'lib').symlink_to(prefix / 'lib', target_is_directory=True)
        marker = directory / 'share/ament_index/resource_index/packages' / PACKAGE
        marker.parent.mkdir(parents=True)
        marker.touch()
        environment = dict(os.environ)
        environment['AMENT_PREFIX_PATH'] = os.pathsep.join(
            [str(directory), environment['AMENT_PREFIX_PATH']])
        environment['PITCH_BENCH_FLOOR_TOP_M'] = str(FLOOR_TOP_M)
        # The Windows client uses the private RViz configuration path to identify this window.
        print('CORIG_RVIZ_CONFIG=' + str(share / 'config/right_arm.rviz'), flush=True)
        with subprocess.Popen(args, env=environment) as launch:
            try:
                return launch.wait()
            except KeyboardInterrupt:
                # The launch command also sees Ctrl+C. Keep the model until it exits.
                return launch.wait()


if __name__ == '__main__':
    raise SystemExit(main())
