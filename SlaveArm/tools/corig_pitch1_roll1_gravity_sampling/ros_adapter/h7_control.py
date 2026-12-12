#!/usr/bin/env python3
"""Launch the real-arm planner with this project's bench configuration."""
from pathlib import Path
import sys

# The standalone plugin embeds the owner beside this entry; source checkouts share tools/.
sys.path.append(str(Path(__file__).resolve().parents[2]))
from bench_floor import FLOOR_TOP_M
from h7_control_common import H7Control as BaseControl, run
from h7_feedback_health import hold_errors


class H7Control(BaseControl):
    """Require this bench floor before accepting a planned move."""
    floor_top_m = FLOOR_TOP_M

    def readiness(self, now):
        """Report when a stopped bench arm can explicitly acquire hold again."""
        feedback = self.feedback or {}
        reason = self.feedback_error(now)
        may_reset_hold = False
        if not reason:
            if not self.operator_id:
                reason = '等待 CoRig 建立控制连接'
            elif self.task is not None or self.reference_at is not None:
                reason = 'ROS 正在执行轨迹'
            elif not self.planner.server_is_ready():
                reason = 'ROS 实机规划服务未就绪'
            else:
                # A completed local takeover can invalidate the old STOP acknowledgement.
                # A new explicit STOP may reacquire hold; it must never replay the old move.
                seq = feedback.get('request_id')
                may_reset_hold = (self.ids.get(seq, (None, None))[0] == 'stop'
                                  and self.manual_id in (None, seq) and now >= self.manual_until
                                  and feedback.get('joints_still') is True
                                  and feedback.get('flags', 0) & 0x60 != 0x60)
                if may_reset_hold:
                    reason = '机械臂已停稳，H7 尚未确认本次保持。请点「重新确认保持」。'
                else:
                    reason = self.handoff_error(now) or '、'.join(hold_errors(feedback))
        return dict(ros_ready=not reason, ros_ready_reason=reason, can_reset_hold=may_reset_hold)


if __name__ == "__main__":
    run(H7Control)
