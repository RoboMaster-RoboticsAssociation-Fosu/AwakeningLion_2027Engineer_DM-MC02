"""Replay Pi messages through a project adapter. Run in its ROS environment with the adapter directory argument."""
from pathlib import Path
import sys
from types import SimpleNamespace


def replay(adapter):
    """Use the packaged controller and observe STOP at the transport boundary."""
    sys.path.insert(0, str(adapter.resolve()))
    from h7_control import H7Control
    if (adapter/'matrix_control.py').is_file():
        from matrix_control import MatrixControl
        assert issubclass(MatrixControl, H7Control)
    sent = []
    def start():
        owner = SimpleNamespace(reference_at=1., reference_first=19, reference_failed=False,
                                task={'id': 7, 'cancelled': False}, ros_motion={'message':'planning'},
                                ids={18: ('timed_reference', None), 19: ('timed_reference', None)},
                                manual_id=None, send=sent.append)
        owner.cancel = lambda reason: H7Control.cancel(owner, reason)
        return owner
    def status(owner, **fields):
        H7Control.on_feedback(owner, dict(kind='status', **fields), 10.)
    def progress(owner, first, applied, phase=1, **fields):
        status(owner, trajectory_progress=dict(first_request=first, applied=applied,
                                               phase=phase, received=applied, **fields))

    owner = start()
    status(owner)
    assert owner.ros_motion['message'] == 'planning'
    progress(owner, 18, 1, 2, reason='old segment')
    assert owner.reference_at == 1. and not sent
    progress(owner, 19, 0)
    assert '首点' in owner.ros_motion['message']
    for _ in range(2):
        progress(owner, 19, 3)
        assert '已采用 3 点' in owner.ros_motion['message']
    progress(owner, 19, 3, 2, reason='轨迹被 H7 中止（0x022FF055）')
    assert sent == ['stop'] and 'USB 控制租约超时' in owner.ros_motion['message']
    progress(owner, 19, 3, 2)
    assert sent == ['stop']

    owner = start()
    def fault(request, code):
        status(owner, feedback={'faults':[{'request_id':request, 'code':code}]})
    fault(18, 0x062FF0A6)
    assert owner.reference_at == 1.
    fault(19, 0x062FF0A6)
    assert owner.reference_failed and '遥控冻结' in owner.ros_motion['message']
    owner = start()
    status(owner, feedback={'request_id':19, 'bridge_rejection':'旧协议撤销'})
    assert owner.ros_motion['message'] == '旧协议撤销'


if __name__ == '__main__':
    replay(Path(sys.argv[1]))
