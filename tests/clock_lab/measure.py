"""Compare mock joint feedback against the recorded clock at 0.25 ms increments."""

import sys

import numpy as np

d = np.load(sys.argv[1] if len(sys.argv) > 1 else "measured.npz")
t, q, actual, source = (d[k] for k in ("t", "q", "actual", "ts"))
if "targets" in d:
    print(
        "adjusted arm entries",
        np.count_nonzero(q[:, :12] != d["targets"][:, :12]),
        "jaw zero corrections",
        np.count_nonzero(q[:, 12:] != d["targets"][:, 12:]),
    )
    q = d["targets"]
valid = (t >= 0) & (t < source[-1])
assert np.all(np.diff(t) > 0) and valid.sum() > 0
lead = int(d["lead_ns"]) if "lead_ns" in d else 0
samples = source[d["indices"]] if "indices" in d else source
print("skipped gripper samples", len(source) - len(samples))
print("simulation lead ms", lead / 1e6)
print("duration", source[-1] / 1e9, "last publication", d["sent"][-1] / 1e9)
print(
    "send offset ms median/p99/max",
    np.percentile((d["sent"] + lead - samples) / 1e6, [50, 99, 100]),
)
print("max endpoint deviation", np.max(np.abs(q[-1] - actual[-1])))
for label, indexes in [
    ("left", range(6)),
    ("right", range(6, 12)),
    ("left jaw", [12]),
    ("right jaw", [13]),
]:
    moving = [j for j in indexes if np.ptp(q[:, j]) > 0.01]
    if not moving:
        print(label, "no significant movement")
        continue
    offsets = np.arange(-30, 160.1, 0.25)
    errors = np.array(
        [
            [
                np.sum(
                    (np.interp(t[valid] - i * 1e6, source, q[:, j]) - actual[valid, j])
                    ** 2
                )
                for i in offsets
            ]
            for j in moving
        ]
    )
    print(label, "best fit ms", offsets[np.argmin(errors.sum(axis=0))])
    if len(moving) > 1:
        print(
            "per-joint ms",
            dict(
                zip(
                    [str(d["names"][j]) for j in moving],
                    offsets[errors.argmin(axis=1)].tolist(),
                )
            ),
        )


def crossings(time, values):
    at = np.flatnonzero(np.diff(values > 0.3))
    return time[at] + (0.3 - values[at]) / (values[at + 1] - values[at]) * (
        time[at + 1] - time[at]
    )


a, b = crossings(source, q[:, 13]), crossings(t, actual[:, 13])
print("right jaw crossings", len(a), len(b))
if len(a) == len(b) and len(a):
    print("crossing differences ms", np.round((b - a) / 1e6, 2))
