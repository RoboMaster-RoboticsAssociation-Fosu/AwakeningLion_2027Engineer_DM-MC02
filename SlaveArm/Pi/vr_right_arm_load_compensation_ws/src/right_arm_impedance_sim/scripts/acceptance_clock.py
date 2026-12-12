"""Estimate board-clock source-to-acceptance time from successive accepted IDs."""
from collections import deque
from statistics import median

# H7 wire contract, measured from the echoed device sample.
EFFORT_TTL_MS = 150


class AcceptanceClock:
    def __init__(self, initial_ms=40.):
        self.last = None
        self.samples = deque(maxlen=15)
        self.estimate_ms = initial_ms

    def observe(self, diag_ms, accepted, source_ms, cadence_ms):
        """Return bounds in ms on change of ID. Only compare timestamps from the H7."""
        now = int(diag_ms) & 0xffffffff
        before = self.last
        if before is not None and not 0 < ((now - before[0]) & 0xffffffff) < 0x80000000:
            return None
        self.last = now, accepted
        if before is None or accepted is None or source_ms is None or before[1] == accepted:
            return None
        age = (now - int(source_ms)) & 0xffffffff
        if age >= 0x80000000:
            return None
        interval = (now - before[0]) & 0xffffffff
        lower = max(0, age - interval)
        # The real drive accepts an effort only within the source-feedback TTL.
        upper = min(age, EFFORT_TTL_MS)
        if lower > upper:
            return None
        # The last accepted sample often arrived near the end of the diagnostic interval.
        # This median is a prediction heuristic. The observed information is the interval.
        candidate = max(lower, min(upper, age - .5 * cadence_ms))
        self.samples.append(candidate)
        self.estimate_ms = median(self.samples)
        return lower, upper
