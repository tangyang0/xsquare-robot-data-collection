"""Cross-check each target with independently named CSV columns, not packet order."""

import csv
import sys
from pathlib import Path

import numpy as np


def verify(path, folder):
    result = np.load(path, allow_pickle=False)
    if "names" not in result:
        raise ValueError("Unlabelled mock result, repeat with labelled joints")
    expected = {}
    times = None
    for side in ("left", "right"):
        for kind in ("arm", "gripper"):
            with (folder / "follower" / f"{side}_{kind}.csv").open(
                encoding="utf-8-sig"
            ) as f:
                rows = list(csv.DictReader(f))
            stamps = np.array([int(row["source_ns"]) for row in rows], dtype=np.int64)
            if times is None:
                times = stamps
            np.testing.assert_array_equal(stamps, times)
            for key in rows[0]:
                if key.endswith("_position"):
                    expected["mock_" + key.removesuffix("_position")] = [
                        float(row[key]) for row in rows
                    ]
    names = list(result["names"])
    order = [
        f"mock_{side}_arm_joint{k}" for side in ("left", "right") for k in range(1, 7)
    ]
    order.extend(["mock_left_arm_gripper", "mock_right_arm_gripper"])
    if names != order or set(names) != set(expected):
        raise ValueError("Unexpected controller mapping")
    np.testing.assert_array_equal(result["ts"], times - times[0])
    for col, name in enumerate(names):
        np.testing.assert_array_equal(result["q"][:, col], expected[name], err_msg=name)
    print(
        f"Verified {len(times)} timestamps and {len(times) * len(names)} source values from four files"
    )
    if "targets" in result:
        commanded = result["targets"]
        source = result["q"]
        if commanded.shape != source.shape or not np.isfinite(commanded).all():
            raise ValueError("Missing or invalid mock commands")
        if str(result["mode"]) == "forward":
            np.testing.assert_array_equal(commanded, source)
            return
        np.testing.assert_array_equal(
            commanded[:, 12:], np.maximum(source[:, 12:], 0.0)
        )
        changed = np.argwhere(commanded[:, :12] != source[:, :12])
        for i, j in changed:
            if names[j] != "mock_right_arm_joint3" or not 0 < i < len(times) - 1:
                raise ValueError("Unexpected correction")
            if source[i - 1, j] != source[i, j]:
                raise ValueError("No repeated sample")
            ref = np.interp(
                times[i] - times[i - 1],
                [0, times[i + 1] - times[i - 1]],
                source[[i - 1, i + 1], j],
            )
            np.testing.assert_allclose(commanded[i, j], ref, atol=1e-12, rtol=0.0)
        speed = np.abs(np.diff(commanded[:, :12], axis=0)) / (
            np.diff(times)[:, None] / 1.0e9
        )
        bounds = np.array(([4.188] * 3 + [6.77] * 3) * 2)
        if np.any(speed > bounds):
            raise ValueError("Arm position differences exceed the model velocities")
        print(
            "Arm edits",
            changed.tolist(),
            "max right J3 difference rate",
            speed[:, 8].max(),
        )


if __name__ == "__main__":
    verify(Path(sys.argv[1]), Path(sys.argv[2]))
