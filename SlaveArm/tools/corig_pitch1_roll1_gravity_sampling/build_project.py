"""Save the standalone CoRig single-arm gravity project with its bundled user plugin."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import zipfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', required=True)
    parser.add_argument('--data-dir', required=True)
    parser.add_argument('--python', required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    name = '重补薄弱区采样'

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
    if state['application'] != 'CoRig' or state.get('dirty') or state.get('project') not in ('未命名工程', name):
        raise RuntimeError('请使用空白或已保存的重补调试实例')
    if state.get('runtime', {}).get('running') or state.get('runtime', {}).get('active'):
        raise RuntimeError('请先停止该工程')
    api('preferences.set', {'python': args.python})
    api('project.new', {'name': name, 'discard': False})
    plugin = json.loads((root / 'arm_focus_gravity.json').read_text(encoding='utf-8'))
    manifest = dict(format='corig-plugin', package_api=1, id=plugin['id'], name=plugin['name'],
                    version=plugin['version'], implementation='python', plugins=[plugin])
    package = root.parents[1] / 'build' / 'corig_focus_gravity' / 'focus_gravity.crpl'
    package.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(package, 'w', zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('plugin.json', json.dumps(manifest, ensure_ascii=False))
        for path in [plugin['code_file'], *plugin['resource_files']]:
            archive.write(root / path, path)
    api('plugin.import', {'path': str(package)})
    api('graph.node.add', {'id': 'arm', 'plugin': 'user.arm.focus_gravity_sampling',
                           'title': '重补薄弱区采样', 'position': [100, 100]})
    api('ui.item.patch', {'id': 'root', 'properties': {'width': 1920, 'height': 1000, 'grid_size': 8}})
    api('ui.view.add', {'id': 'control_panel', 'node': 'arm', 'view': 'control',
                        'properties': {'x': 8, 'y': 8, 'width': 936, 'height': 984}})
    api('ui.view.add', {'id': 'identification_panel', 'node': 'arm', 'view': 'identification',
                        'properties': {'x': 952, 'y': 8, 'width': 960, 'height': 984}})
    if not api('project.validate').get('valid') or api('graph.overlaps'):
        raise RuntimeError('重补项目检查失败')
    saved = api('project.save', {'path': str(root / '重补薄弱区采样.crpj'), 'include_plugins': True})
    print(json.dumps(saved, ensure_ascii=False))


if __name__ == '__main__':
    main()

