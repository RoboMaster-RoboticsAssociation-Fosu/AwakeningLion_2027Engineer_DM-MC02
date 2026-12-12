"""Reconnection uses the newest absolute edit for the same authorized H7 selection."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import runpy
import time
import unittest
from unittest.mock import Mock
from std_msgs.msg import String

Sync=runpy.run_path(str(Path(__file__).resolve().parents[1]/'scripts/operator_sync'))['OperatorSync']


def packet(**fields):
    return String(data=json.dumps(fields))


class TestOperatorSync(unittest.TestCase):
    def test_retry_and_epoch_change(self):
        pc=Mock()
        pc.key=pc.selection=31
        pc.last_state=time.monotonic();pc.origin='pc';pc.seq=0;pc.pending={};pc.last_wait=time.monotonic()
        pc.retry=lambda:Sync.retry(pc)
        pc.permission=Mock()
        pc.mass=0.
        Sync.set_intent(pc,'opening',.25)
        Sync.set_intent(pc,'opening',.5)
        latest=json.loads(pc.channel.publish.call_args.args[0].data)
        self.assertEqual(latest['edit']['opening']['value'],.5)
        pc.channel.reset_mock()
        with redirect_stdout(io.StringIO()):
            Sync.snapshot(pc,packet(fresh=False,grant=0,ack={}))
            stale=dict(tool=dict(value=dict(enabled=True)))
            Sync.snapshot(pc,packet(fresh=True,grant=31,payload_kg=0.,ack=stale))
            self.assertEqual(pc.pending,{})
            pc.channel.publish.assert_not_called()
            pc.restore.publish.assert_not_called()
            Sync.snapshot(pc,packet(fresh=True,grant=32,payload_kg=0.,ack={}))
            self.assertEqual(pc.pending,{})
    def test_board_rejects_replays_and_stale_authority(self):
        board=Mock()
        board.key=board.selection=31;board.last_state=time.monotonic()
        board.data={};board.response={};board.seen={}
        edit=dict(opening=dict(origin='pc',seq=3,value=.25))
        request=packet(grant=31,edit=edit)
        Sync.receive(board,request);Sync.receive(board,request)
        self.assertEqual(board.grip.publish.call_count,1)
        edit['opening']['seq']=4
        board.data['remote_backoff']=True
        Sync.receive(board,packet(grant=31,edit=edit))
        board.data.clear()
        Sync.receive(board,packet(grant=30,edit=edit))
        board.last_state=0.
        Sync.receive(board,packet(grant=31,edit=edit))
        self.assertEqual(board.grip.publish.call_count,1)
