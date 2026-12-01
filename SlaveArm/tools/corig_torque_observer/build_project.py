"""Create and validate the standalone CoRig project through its native API."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', required=True)
    parser.add_argument('--data-dir', required=True)
    parser.add_argument('--python', required=True)
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent

    def api(operation, values=None):
        with tempfile.TemporaryDirectory(prefix='corig_torque_') as temp:
            request = Path(temp) / 'request.json'
            request.write_text(json.dumps(values or {}, ensure_ascii=False), encoding='utf-8')
            result = subprocess.run([args.cli, 'api', operation, '--json-file', str(request),
                                     '--data-dir', args.data_dir, '--wait'],
                                    capture_output=True, text=True, encoding='utf-8')
            message = json.loads(result.stdout)
            if result.returncode or not message.get('ok'):
                raise RuntimeError(message)
            return message['result']

    state = api('app.state')
    name = '从臂重补观测'
    if (state['application'] != 'CoRig' or state['dirty'] or state['runtime']['active'] or
            state['project'] not in ('未命名工程', name)):
        raise RuntimeError('请使用空白或已保存且停止的观测项目实例')
    api('preferences.set', {'python': args.python})
    api('project.new', {'name': name, 'discard': False})
    api('plugin.import', {'path': str(directory / 'torque_observer.json')})
    api('graph.node.add', {'id': 'torque_observer', 'plugin': 'user.arm.torque_observer',
                           'title': 'H7 重补观测', 'position': [100, 100]})
    api('ui.item.patch', {'id': 'root', 'properties': {'width': 1216, 'height': 840, 'grid_size': 8}})
    api('ui.view.add', {'id': 'observer_panel', 'node': 'torque_observer', 'view': 'observer',
                        'properties': {'x': 8, 'y': 8, 'width': 1200, 'height': 824}})
    if not api('project.validate')['valid'] or api('graph.overlaps'):
        raise RuntimeError('工程校验失败')
    saved = api('project.save', {'path': str(directory / 'arm_torque_observer.corig'), 'include_plugins': True})
    print(json.dumps(saved, ensure_ascii=False))


if __name__ == '__main__':
    main()
