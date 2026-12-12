"""Save the standalone CoRig single-arm gravity project with its bundled user plugin."""
import argparse
import sys
import json
from pathlib import Path
import subprocess
import tempfile

# Build-time dependency. The saved project contains all runtime resources.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from package_arm_plugin import package_arm_plugin


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', required=True)
    parser.add_argument('--data-dir', required=True)
    parser.add_argument('--python', required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    name = 'Roll 轴重补调试'

    def api(operation, values=None):
        with tempfile.TemporaryDirectory(prefix='corig_gravity_') as directory:
            request = Path(directory) / 'request.json'
            request.write_text(json.dumps(values or {}, ensure_ascii=False), encoding='utf-8')
            result = subprocess.run([args.cli, 'api', operation, '--json-file', str(request),
                                     '--data-dir', args.data_dir, '--wait'],
                                    capture_output=True, text=True, encoding='utf-8')
            answer = json.loads(result.stdout)
            if result.returncode or not answer.get('ok'):
                raise RuntimeError(answer)
            return answer['result']

    state = api('app.state')
    if state['application'] != 'CoRig' or state.get('dirty') or state.get('project') not in ('未命名工程', '从臂重补调试 V2', name):
        raise RuntimeError('请使用空白或已保存的重补调试实例')
    if state.get('runtime', {}).get('running') or state.get('runtime', {}).get('active'):
        raise RuntimeError('请先停止该工程')
    api('preferences.set', {'python': args.python})
    api('project.new', {'name': name, 'discard': False})
    package = package_arm_plugin(root, 'arm_roll_gravity.json')
    api('plugin.import', {'path': str(package)})
    api('graph.node.add', {'id': 'arm', 'plugin': 'user.arm.roll_gravity_tuning',
                           'title': 'Roll 轴重补调试', 'position': [100, 100]})
    api('ui.item.patch', {'id': 'root', 'properties': {'width': 1920, 'height': 1000, 'grid_size': 8}})
    api('ui.view.add', {'id': 'control_panel', 'node': 'arm', 'view': 'control',
                        'properties': {'x': 8, 'y': 8, 'width': 936, 'height': 984}})
    api('ui.view.add', {'id': 'identification_panel', 'node': 'arm', 'view': 'identification',
                        'properties': {'x': 952, 'y': 8, 'width': 960, 'height': 984}})
    if not api('project.validate').get('valid') or api('graph.overlaps'):
        raise RuntimeError('重补项目检查失败')
    saved = api('project.save', {'path': str(root / 'arm_roll_gravity.crpj'), 'include_plugins': True})
    print(json.dumps(saved, ensure_ascii=False))


if __name__ == '__main__':
    main()

