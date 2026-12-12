"""Create and validate the standalone CoRig project through its native API."""
import argparse
import io
import json
from pathlib import Path
import subprocess
import tempfile
import zipfile
import zlib

import cbor2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', required=True)
    parser.add_argument('--data-dir', required=True)
    parser.add_argument('--python', required=True)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--vr-package', type=Path, help='Native RightArmVR.crpl to embed')
    args = parser.parse_args()
    directory = Path(__file__).resolve().parent

    def api(operation, values=None):
        with tempfile.TemporaryDirectory(prefix='corig_impedance_') as temp:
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
    name = '上位机控制'
    if (state['application'] != 'CoRig' or state['dirty'] or state['runtime']['active'] or
            state['project'] not in ('未命名工程', '末端阻抗实机对照', name)):
        raise RuntimeError('请使用空白或已保存且停止的观测项目实例')
    api('preferences.set', {'python': args.python})
    api('project.new', {'name': name, 'discard': False})
    # Package the real code and view so a clean CoRig instance can reopen this project.
    plugin = json.loads((directory / 'cartesian_impedance.json').read_text(encoding='utf-8'))
    manifest = dict(format='corig-plugin', package_api=1, id=plugin['id'], name=plugin['name'],
                    version=plugin['version'], implementation='python', plugins=[plugin])
    package = directory.parents[1] / 'build' / 'corig_cartesian_impedance' / 'cartesian_impedance.crpl'
    package.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(package, 'w', zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('plugin.json', json.dumps(manifest, ensure_ascii=False))
        for entry in [plugin['code_file'], *plugin['resource_files']]:
            archive.write(directory / entry, entry)
    api('plugin.import', {'path':str(package)})
    standalone = (directory.parent/'corig_right_arm_vr'/'单臂VR控制.crpj').read_bytes()
    if not standalone.startswith(b'CoRig\x00CPP3\n'):
        raise RuntimeError('单臂 VR 工程格式不支持')
    original = cbor2.loads(zlib.decompress(standalone[15:]))
    requested_vr = None
    for embedded in original['plugin_packages']:
        data = embedded['data']
        packaged = package.parent/f"{embedded['id']}.crpl"
        if embedded['id'] == 'user.right_arm_vr':
            if args.vr_package:
                data = args.vr_package.read_bytes()
            # The native implementation is shared with the standalone VR project.
            with zipfile.ZipFile(io.BytesIO(data)) as source:
                manifest = json.loads(source.read('plugin.json'))
                if not args.vr_package:
                    manifest['version'] = '1.0.1'
                else:
                    requested_vr = manifest['version']
                node = manifest['plugins'][0]
                node['views']['compact'] = {'qml': 'VrCompact.qml'}
                with zipfile.ZipFile(packaged, 'w', zipfile.ZIP_DEFLATED) as target:
                    for filename in source.namelist():
                        if filename != 'plugin.json':
                            target.writestr(filename, source.read(filename))
                    target.writestr('plugin.json', json.dumps(manifest, ensure_ascii=False))
                    target.write(directory/'VrCompact.qml', 'VrCompact.qml')
        else:
            packaged.write_bytes(data)
        api('plugin.import', {'path': str(packaged)})
    for node in original['nodes']:
        x, _ = node['position']
        api('graph.node.add', {'id': node['id'], 'plugin': node['plugin'],
            'title': node['title'], 'position': [x, 360]})
        config = dict(node['config'])
        if node['id'] == 'right_arm':
            config['auto_start'] = False
        api('node.configure', {'node': node['id'], 'changes': config, 'persist': True})
    for wire in original['wires']:
        api('graph.wire.add', {key: wire[key] for key in ('id','source','target')})
    api('graph.node.add', {'id': 'cartesian_impedance', 'plugin': 'user.arm.cartesian_impedance',
                           'title': '实机 ROS / H7 附加力矩', 'position': [100, 100]})
    api('ui.item.patch', {'id': 'root', 'properties': {'width': 1216, 'height': 896, 'grid_size': 8}})
    api('ui.view.add', {'id': 'observer_panel', 'node': 'cartesian_impedance', 'view': 'observer',
                        'properties': {'x': 8, 'y': 8, 'width': 1200, 'height': 824}})
    api('ui.view.add', {'id': 'right_status', 'node': 'right_arm', 'view': 'compact',
                        'properties': {'x': 32, 'y': 840, 'width': 1152, 'height': 48}})
    if not api('project.validate')['valid'] or api('graph.overlaps'):
        raise RuntimeError('工程校验失败')
    saved = api('project.save', {'path': str((args.output or directory/'arm_cartesian_impedance.crpj').resolve()), 'include_plugins': True})
    if requested_vr and not any(item['id'] == 'user.right_arm_vr' and item['version'] == requested_vr
                                for item in saved['dependencies']):
        raise RuntimeError('构建实例仍加载旧版 VR 插件。以本地 VR 插件版本重新打开已保存的工程，再保存并核对嵌入版本。')
    print(json.dumps(saved, ensure_ascii=False))


if __name__ == '__main__':
    main()
