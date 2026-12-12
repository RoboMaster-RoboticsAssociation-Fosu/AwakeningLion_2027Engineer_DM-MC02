import unittest

from acceptance_clock import AcceptanceClock
from timing_trace import timing


class BoardClockTests(unittest.TestCase):
    def test_wrapped_clock_and_stale_report(self):
        clock = AcceptanceClock()
        self.assertIsNone(clock.observe(0xfffffff0, 9, None, 10))
        self.assertEqual(clock.observe(4, 10, 0xffffffd0, 10), (32, 52))
        self.assertIsNone(clock.observe(1, 11, 0xffffffd0, 10))
        self.assertIsNone(clock.observe(12, 10, 0xffffffd0, 10))
        self.assertEqual(clock.estimate_ms, 47)

    def test_wire_id_is_independent_of_host_id(self):
        tick = dict(session=3, epoch=8, id=17, stamp=70, host_received_s=10., host_sent_s=10.001, host_reference_s=9.99)
        def report(stamp, wire, peer=None, source=None):
            return dict(session=3, epoch=8, mode_ms=stamp, accepted=wire, accepted_peer_id=peer, source_feedback_ms=source)
        rows = [dict(effort_ticks=[tick], drive_samples=[report(100, 200), report(120, 201, 17, 70),
                     report(140, 202, 17, 69), report(160, 17)])]
        result, = timing(rows)
        self.assertEqual(result["matching_observations"], 1)
        self.assertEqual(result["source_to_accept_lower_ms"]["median"], 30)
        self.assertEqual(result["source_to_accept_upper_ms"]["median"], 50)
        self.assertAlmostEqual(result["host_rx_to_send_ms"]["median"], 1)
