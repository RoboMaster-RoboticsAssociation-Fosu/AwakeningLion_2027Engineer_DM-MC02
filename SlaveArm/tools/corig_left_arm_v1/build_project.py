"""Rebuild the self-contained CoRig project through its actual native API.

Use a dedicated --data-dir instance. This script never connects a device and
refuses to replace a different or unsaved design.
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile


def main():
    """Import the real plugin, wire record/plot views, validate, and save one project."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', required=True)
    parser.add_argument('--data-dir', required=True)
    parser.add_argument('--python', required=True)
    arguments = parser.parse_args()
    root = Path(__file__).resolve().parent

    def api(operation, values=None):
        with tempfile.TemporaryDirectory(prefix='corig_left_request_') as directory:
            request = Path(directory) / 'request.json'
            request.write_text(json.dumps(values or {}, ensure_ascii=False), encoding='utf-8')
            result = subprocess.run([arguments.cli, 'api', operation, '--json-file', str(request),
                '--data-dir', arguments.data_dir, '--wait'], capture_output=True, text=True, encoding='utf-8')
            answer = json.loads(result.stdout)
            if result.returncode or not answer.get('ok'):
                raise RuntimeError(answer)
            return answer['result']

    state = api('app.state')
    if state.get('dirty') or state.get('project') not in ('未命名工程', '左从臂控制与标定 V1'):
        raise RuntimeError('Use an empty dedicated CoRig instance; do not overwrite another project')
    api('runtime.stop')
    api('preferences.set', {'python': arguments.python})
    api('project.new', {'name': '左从臂控制与标定 V1', 'discard': False})
    api('plugin.import', {'path': str(root / 'left_arm.json')})
    api('graph.node.add', {'id': 'left_arm', 'plugin': 'user.left_arm.control_v1',
                          'title': '左从臂 · 正式控制与标定', 'position': [100, 100]})
    api('graph.node.add', {'id': 'record', 'plugin': 'data.record', 'title': '原始反馈与状态记录',
                          'position': [600, 100], 'config': {'data_type': 'samples'}})
    channels = [name + '.position' for name in
                ('yaw', 'pitch1', 'roll1', 'pitch2', 'roll2', 'pitch3', 'roll3')] + ['grip_drive_rad']
    api('graph.node.add', {'id': 'curves', 'plugin': 'plot.curves', 'title': '夹爪标定曲线',
                          'position': [1150, 100], 'config': {'channels': channels, 'window_seconds': 20,
                            'max_points': 20000, 'x_label': '采样时间', 'x_unit': 's',
                            'y_label': '各通道按名称所示单位', 'y_unit': ''}})
    api('graph.wire.add', {'id': 'record_feedback', 'source': ['left_arm', 'samples'],
                          'target': ['record', 'in']})
    api('graph.wire.add', {'id': 'plot_feedback', 'source': ['record', 'out'],
                          'target': ['curves', 'samples']})
    api('ui.item.patch', {'id': 'root', 'properties': {'width': 1920, 'height': 1000, 'grid_size': 8}})
    api('ui.view.add', {'id': 'control_panel', 'node': 'left_arm', 'view': 'control',
                       'properties': {'x': 8, 'y': 8, 'width': 1136, 'height': 984}})
    api('ui.view.add', {'id': 'recorder_panel', 'node': 'record', 'view': 'recorder',
                       'properties': {'x': 1152, 'y': 912, 'width': 760, 'height': 80}})
    api('ui.view.add', {'id': 'curve_panel', 'node': 'curves', 'view': 'plot',
                       'properties': {'x': 1152, 'y': 8, 'width': 760, 'height': 896}})
    print('Validation:', json.dumps(api('project.validate'), ensure_ascii=False))
    print('Overlaps:', json.dumps(api('graph.overlaps'), ensure_ascii=False))
    print('Saved:', json.dumps(api('project.save', {'path': str(root / 'left_arm_control_v1.crpj'),
                                                  'include_plugins': True}), ensure_ascii=False))


if __name__ == '__main__':
    main()
