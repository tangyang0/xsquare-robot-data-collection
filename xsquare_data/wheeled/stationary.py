import math

from xsquare_data.playback.replay_limits import LIMITS


def stationary(history, now):
    wheel = LIMITS.wheeled
    for key, n in ((6, 6), (14, 6), (3, 2), (4, 1), (5, 3), (7, 1), (15, 1)):
        h = history.get(key)
        if (not h or now - h[-1][0] > wheel.stationary_age_ms / 1000
                or h[-1][0] - h[0][0] < wheel.stationary_span_ms / 1000):
            return False
        for _, row in h:
            if len(row) != n or not all(map(math.isfinite, row)):
                return False
        limit = wheel.stationary_base_lift_delta if key in (4, 5) else wheel.stationary_joint_rad
        if any(max(axis) - min(axis) > limit for axis in zip(*(v for _, v in h))):
            return False
    return True
