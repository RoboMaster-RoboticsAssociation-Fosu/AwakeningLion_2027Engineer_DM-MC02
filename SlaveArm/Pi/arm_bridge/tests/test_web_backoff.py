import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from h7_web_remote import WebRemoteState


class TestGrace(unittest.TestCase):
    def test_delayed_replies_keep_selection_but_do_not_enable_input(self):
        now = [0.]
        state = WebRemoteState(lambda: now[0])
        state.observe({'usb_feedback_live':True, 'remote':{'physical_live':False}})
        page = state.attach()
        events = [state.read(page)['event']]
        state.acknowledge(page, events[0])
        token = state.take_packet()['controller']
        for tick in range(1, 41):
            now[0] = tick / 20
            events.append(state.read(page)['event'])
            if tick >= 13:
                state.acknowledge(page, events[tick-12])
            if tick >= 10:
                self.assertTrue(state.input_backoff())
                state.update(page, 'wheel', 99)
                self.assertEqual(state.controls['wheel'], 0)
            self.assertEqual(state.take_packet()['controller'], token)
        # A new timely response recovers permission. The old wheel input stays neutral.
        state.acknowledge(page, events[-1])
        self.assertFalse(state.input_backoff())
        self.assertEqual(state.controls['wheel'], 0)
        state.update(page, 'wheel', 70)
        self.assertEqual(state.controls['wheel'], 70)
        self.assertEqual(state.take_packet()['controller'], token)

    def test_replay_cannot_extend_grace_or_rearm(self):
        now = [0.]
        state = WebRemoteState(lambda: now[0])
        state.observe({'usb_feedback_live':True, 'remote':{'physical_live':False}})
        page = state.attach()
        state.acknowledge(page, state.read(page)['event'])
        now[0] = .2
        delayed = state.read(page)['event']
        now[0] = .85
        state.acknowledge(page, delayed)
        now[0] = 1.19
        state.acknowledge(page, delayed)
        self.assertTrue(state.take_packet()['active'])
        now[0] = 1.2
        self.assertFalse(state.take_packet()['active'])
        self.assertIsNone(state.take_packet())
        page = state.attach()
        new_event = state.read(page)['event']
        now[0] = 1.85
        state.acknowledge(page, new_event)
        self.assertFalse(state.read(page)['can_input'])
        self.assertIsNone(state.take_packet())

    def test_last_real_ack_owns_grace(self):
        t=[0.]
        state=WebRemoteState(lambda:t[0])
        state.observe(dict(usb_feedback_live=True, remote={'physical_live':False}))
        page=state.attach()
        state.acknowledge(page,state.read(page)['event'])
        token=state.take_packet()['controller']
        stale=state.read(page)['event']
        t[0]=.5
        state.acknowledge(page,stale)
        self.assertTrue(state.read()['input_backoff'])
        state.detach(page)
        t[0]=.999
        self.assertEqual(state.take_packet()['controller'],token)
        t[0]=1.
        self.assertFalse(state.take_packet()['active'])
        self.assertIsNone(state.take_packet())
