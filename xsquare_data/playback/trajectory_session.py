"""One trajectory action plus two time-indexed gripper streams.

Transport independent. A controller-specific owner must supply the action handle,
feedback checks and a confirmed cancel. This module cannot acquire control.
"""

import time
from bisect import bisect_right
from dataclasses import dataclass
from itertools import pairwise


class ReplayInterrupted(RuntimeError):
    pass


@dataclass(frozen=True)
class Dispatch:
    indices: tuple
    offsets_ns: tuple
    completed_ns: int


def run_timed(
    action, offsets, start_ns, *, watchdog_ns, clock=time.monotonic_ns, sleep=time.sleep
):
    """Use absolute deadlines. Discard obsolete setpoints, never catch up in bursts.

    'action' owns the accepted trajectory for the entire call, including startup
    validation and cancellation. The feedback watchdog must cover each tick.
    """
    completed = False
    try:
        offsets = tuple(map(int, offsets))
        if (
            len(offsets) < 2
            or offsets[0] != 0
            or watchdog_ns <= 0
            or any(b <= a for a, b in pairwise(offsets))
        ):
            raise ValueError("Invalid trajectory clock")
        if clock() >= start_ns:
            raise ReplayInterrupted("Missed start")
        next_index = 0
        indices, sent = [], []
        while next_index < len(offsets):
            action.check()
            now = clock() - start_ns
            remaining = offsets[next_index] - now
            if remaining > 0:
                sleep(min(remaining, 5_000_000) / 1e9)
                continue
            if -remaining > watchdog_ns:
                raise ReplayInterrupted("Gripper dispatch deadline missed")
            index = bisect_right(offsets, now, lo=next_index) - 1
            action.send_pair(index)
            sent.append(clock() - start_ns)
            indices.append(index)
            if sent[-1] - offsets[index] > watchdog_ns:
                raise ReplayInterrupted("Gripper dispatch stalled")
            next_index = index + 1
        while True:
            action.check()
            if action.finished():
                break
            if clock() - start_ns - offsets[-1] > watchdog_ns:
                raise ReplayInterrupted("Trajectory result overdue")
            sleep(0.002)
        action.confirm_endpoint()
        result = Dispatch(tuple(indices), tuple(sent), clock() - start_ns)
        completed = True
        return result
    finally:
        if not completed:
            action.cancel_and_confirm()
