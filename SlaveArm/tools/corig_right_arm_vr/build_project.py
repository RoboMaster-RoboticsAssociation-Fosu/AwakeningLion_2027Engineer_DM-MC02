"""Assemble the single-arm graph with the local CoRig authoring API and embed its two native packages."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-dir', required=True, help='Data directory of the CoRig build instance')
    parser.add_argument('--cli', type=Path, required=True)
    parser.add_argument('--package', type=Path, required=True, help='RightArmVR.crpl from the native build')
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    target = root / '单臂VR控制.crpj'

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
    if current['application'] != 'CoRig' or current['dirty'] or current['runtime'].get('active'):
        raise RuntimeError('构建实例需已保存，并已停止运行。')
    call('project.new', {'name': '单臂 VR 控制'})
    call('plugin.import', {'path': str(args.package.resolve())})
    for node, plugin, title, x in [
            ('steamvr', 'user.steamvr.source', 'SteamVR 手柄采集', 0),
            ('right_arm', 'user.right_arm_vr.control', 'ROS 2 右臂控制', 480),
            ('haptics', 'user.steamvr.haptics', '右手柄碰撞震动', 960)]:
        call('graph.node.add', {'id': node, 'plugin': plugin, 'title': title, 'position': [x, 0]})
    call('graph.wire.add', {'id': 'hand_frames', 'source': ['steamvr', 'frame'], 'target': ['right_arm', 'frame']})
    call('graph.wire.add', {'id': 'collision_haptics', 'source': ['right_arm', 'haptic'], 'target': ['haptics', 'haptic']})
    call('ui.item.patch', {'id': 'root', 'properties': {'width': 640, 'height': 352, 'grid_size': 16, 'background': '#0e1923'}})
    call('ui.view.add', {'id': 'right_status', 'node': 'right_arm', 'view': 'status',
                         'properties': {'x': 16, 'y': 16, 'width': 608, 'height': 320}})
    if not call('project.validate')['valid'] or call('graph.overlaps'):
        raise RuntimeError('工程结构或节点布局未通过校验。')
    call('project.save', {'path': str(target), 'include_plugins': True})
    print(target)


if __name__ == '__main__':
    main()
