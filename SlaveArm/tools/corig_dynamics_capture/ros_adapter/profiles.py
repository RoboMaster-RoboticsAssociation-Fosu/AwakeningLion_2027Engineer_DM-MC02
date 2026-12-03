"""Canonical matrix shared by ROS, the acquisition engine and offline planning."""
import json
import math
from pathlib import Path

WORKSPACE = '/home/xuyan/workspace/vr_right_arm_ws'
ROWS = json.loads(Path(__file__).with_name('matrix.json').read_text(encoding='utf-8'))
NAMES = [f'right_link_{i:03d}_joint' for i in range(2, 9)]

def profile(stage, leg):
    """Leg -1 repositions to the anchor from fresh feedback before a new attempt."""
    if type(stage) is not int or not 0 <= stage < len(ROWS):
        raise ValueError('动作段编号无效')
    row = ROWS[stage]
    if type(leg) is not int or not -1 <= leg < len(row['points']) - 1:
        raise ValueError('分程编号无效')
    v, a = (15, 18) if leg == -1 else (row['v'], row['a'])
    return [math.radians(q) for q in row['points'][leg+1]], v / 100., a / 100.

