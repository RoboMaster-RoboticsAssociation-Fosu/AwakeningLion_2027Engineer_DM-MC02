"""Build the weighing plugin from source and embed it in a standalone CoRig project."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import zipfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-dir', required=True, help='Data directory of the CoRig build instance')
    parser.add_argument('--cli', type=Path, required=True)
    parser.add_argument('--python', required=True, help='Installed CoRig Python interpreter')
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    target = root / '七轴动态采集.crpj'

    def call(op, values=None):
        """Wait for mutations to complete before using their graph or package state."""
        with tempfile.TemporaryDirectory() as tmp:
            request = Path(tmp) / 'request.json'
            request.write_text(json.dumps(values or {}, ensure_ascii=False), encoding='utf-8')
            proc = subprocess.run([str(args.cli), 'api', op, '--data-dir', args.data_dir,
                                   '--json-file', str(request), '--wait'], capture_output=True, encoding='utf-8')
            answer = json.loads(proc.stdout)
            if proc.returncode or not answer.get('ok'):
                raise RuntimeError(f"{op}: {answer.get('error', proc.stderr)}")
            return answer['result']

    current = call('app.state')
    if (current.get('application') != 'CoRig' or current['dirty'] or current['runtime'].get('active')
            or current['project'] not in ('未命名工程', '七轴动态采集')):
        raise RuntimeError('使用独立且已停止的动态采集构建实例')
    call('preferences.set', {'python': args.python})
    call('project.new', {'name': '七轴动态采集'})
    package = root.parents[1] / 'build' / 'corig_dynamics_capture' / 'dynamics.crpl'
    package.parent.mkdir(parents=True, exist_ok=True)
    plugin = json.loads((root / 'plugin.json').read_text(encoding='utf-8'))['plugins'][0]
    with zipfile.ZipFile(package, 'w', zipfile.ZIP_DEFLATED) as archive:
        for name in ['plugin.json', plugin['code_file'], *plugin['resource_files']]:
            local = root / name
            archive.write(local, name)
    call('plugin.import', {'path': str(package)})
    call('graph.node.add', {'id':'dynamics','plugin':'user.arm.dynamics_capture','title':'七轴动态采集','position':[96,96]})
    call('ui.item.patch', {'id':'root','properties':{'width':1136,'height':800,'grid_size':8,'background':'#101820'}})
    call('ui.view.add', {'id':'matrix','node':'dynamics','view':'dynamics',
                         'properties':{'x':8,'y':8,'width':1120,'height':784}})
    if not call('project.validate')['valid'] or call('graph.overlaps'):
        raise RuntimeError('动态采集工程校验失败')
    call('project.save', {'path':str(target),'include_plugins':True})
    print(target)


if __name__ == '__main__':
    main()
