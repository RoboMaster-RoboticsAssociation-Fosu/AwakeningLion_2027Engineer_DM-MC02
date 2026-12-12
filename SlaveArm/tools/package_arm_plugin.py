"""Bundle the shared ROS owner with each standalone Windows arm plugin."""
import json
import zipfile


def package_arm_plugin(root, definition):
    """Resolve resources from the project's source, then embed them with local runtime names."""
    manifest = json.loads((root / definition).read_text(encoding='utf-8'))
    if 'plugins' in manifest:
        plugin = manifest['plugins'][0]
    else:
        plugin = manifest
        manifest = dict(format='corig-plugin', package_api=1, id=plugin['id'], name=plugin['name'],
                        version=plugin['version'], implementation='python', plugins=[plugin])
    output = root.parents[1] / 'build' / root.name / (root.name + '.crpl')
    output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(output, 'w', zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('plugin.json', json.dumps(manifest, ensure_ascii=False))
        for name in [plugin['code_file'], *plugin['resource_files']]:
            local = root / name
            if name == 'h7_history.py':
                local = root.parent / name
            elif name == 'ros_adapter/h7_control_common.py':
                local = root.parent / 'h7_control_common.py'
            elif root.name == 'corig_payload_weighing' and not local.is_file():
                source = 'ros_adapter/start_h7_control.sh' if name == 'ros_adapter/start_gravity_control.sh' else name
                local = root.parent / 'corig_pitch_gravity_tuning' / source
            archive.write(local, name)
    return output
