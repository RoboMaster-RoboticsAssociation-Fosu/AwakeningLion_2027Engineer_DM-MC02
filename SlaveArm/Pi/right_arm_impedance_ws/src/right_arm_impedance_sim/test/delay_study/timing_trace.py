"""Report host processing and H7 acceptance bounds on their own monotonic clocks."""
import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from acceptance_clock import AcceptanceClock


def describe(values):
    if not values:
        return {"count": 0}
    return dict(zip(("min", "median", "p95", "max"), np.percentile(values, [0, 50, 95, 100]).tolist()), count=len(values))


def timing(rows):
    groups = defaultdict(lambda: dict(ticks={}, drives={}))
    for row in rows:
        for tick in row.get("effort_ticks", ()):
            groups[tick["session"], tick["epoch"]]["ticks"][tick["id"]] = tick
        for drive in row.get("drive_samples", ()):
            groups[drive["session"], drive["epoch"]]["drives"][drive["mode_ms"]] = drive

    results = []
    for (session, epoch), data in groups.items():
        ticks = data["ticks"]
        age, gaps, compute, low, high = [], [], [], [], []
        last = None
        for tick in ticks.values():
            stamp = tick["stamp"]
            if last is not None:
                gap = (stamp - last) & 0xffffffff
                if 0 < gap < 0x80000000:
                    gaps.append(gap)
            last = stamp
            sent = tick.get("host_sent_s")
            if sent is not None:
                compute.append(1000 * (sent - tick["host_received_s"]))
                age.append(1000 * (sent - tick["host_reference_s"]))

        clock = AcceptanceClock()
        matched = 0
        for drive in data["drives"].values():
            tick = ticks.get(drive.get("accepted_peer_id"))
            origin = drive.get("source_feedback_ms")
            paired = tick is not None and tick["stamp"] == origin
            bounds = clock.observe(drive["mode_ms"], drive.get("accepted"), origin if paired else None, 10.)
            if paired:
                matched += 1
            if bounds is not None:
                low.append(bounds[0])
                high.append(bounds[1])
        results.append(dict(session=session, epoch=epoch, efforts=len(ticks), observations=len(data["drives"]),
                            matching_observations=matched, feedback_gap_ms=describe(gaps),
                            host_rx_to_send_ms=describe(compute), reference_age_at_send_ms=describe(age),
                            source_to_accept_lower_ms=describe(low), source_to_accept_upper_ms=describe(high)))
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    with parser.parse_args().trace.open() as stream:
        print(json.dumps(timing(json.loads(line) for line in stream if line.strip()), indent=2))
