"""Find one common motion interval on the aligned episode clock."""

import csv
import math

from xsquare_data.playback.grid import HZ, ticks

LEAD = round(.3 * HZ)
TAIL = round(.5 * HZ)


def motion_window(folder, topics, files, n, *, bounds=None):
    """Half-open frame interval. Ambiguous or stationary captures stay intact."""
    low, high = bounds or (0, n)
    first, last = n, -1
    for key, _, kind in topics:
        if kind not in ("JointState", "Odometry"):
            continue
        if key not in files:
            return low, high
        with (folder / files[key]["csv"]).open(encoding="utf-8-sig", newline="") as f:
            reader = csv.reader(f)
            header = next(reader)
            if kind == "Odometry":
                cols = [header.index(c) for c in ("vx_m_s", "vy_m_s", "wz_rad_s")]
            else:
                cols = [i for i, c in enumerate(header) if c.endswith("_position")]
            if not cols:
                return low, high
            samples = []
            for i, row in enumerate(reader):
                if not low <= i < high:
                    continue
                if row[7] == "missing" or any(not row[j] for j in cols):
                    if i not in (0, n - 1):
                        return low, high
                    continue
                values = tuple(float(row[j]) for j in cols)
                if not all(map(math.isfinite, values)):
                    return low, high
                samples.append((i, values))
        if len(samples) < 2:
            return low, high
        if kind == "Odometry":
            for i, values in samples:
                if max(map(abs, values)) > .003:
                    first, last = min(first, i), max(last, i)
            continue
        # Compare with each endpoint, so slow cumulative motion also counts.
        eps = .001 if key == "lift_joint_states" else .003
        def changed(a, b):
            return any(abs(x-y) > eps for x, y in zip(a, b))
        for i, values in samples:
            if changed(values, samples[0][1]):
                first = min(first, i)
                break
        for i, values in reversed(samples):
            if changed(values, samples[-1][1]):
                last = max(last, i + 1)
                break
    if first == n or last < first:
        return low, high
    return max(low, first - LEAD), min(high, last + 1 + TAIL)


def crop_csv(path, start, grid):
    """Rewrite only the aligned clock. Keep raw stamps, frame IDs and values."""
    tmp = path.with_suffix(".trim")
    missing = interpolated = count = 0
    with path.open(encoding="utf-8-sig", newline="") as src, tmp.open(
        "w", encoding="utf-8-sig", newline=""
    ) as dst:
        reader, writer = csv.reader(src), csv.writer(dst)
        writer.writerow(next(reader))
        for i, row in enumerate(reader):
            if i < start:
                continue
            if count == len(grid):
                break
            missing += row[7] == "missing"
            interpolated += row[7] == "interpolated"
            writer.writerow([count, f"{count / HZ:.9f}", grid[count], *row[3:]])
            count += 1
    if count != len(grid):
        raise ValueError("裁剪时数据帧数不一致")
    tmp.chmod(path.stat().st_mode & 0o777)
    tmp.replace(path)
    return missing, interpolated


def trim_aligned(folder, topics, files, stats, grid):
    # A common edge must be present on every exported stream. Never bridge
    # a gap inside the episode or turn an unusable episode into an empty one.
    n = len(grid)
    valid = bytearray([1]) * n
    for key, stream in files.items():
        if stats[key].get("missing") == 0:
            continue
        with (folder / stream["csv"]).open(encoding="utf-8-sig", newline="") as f:
            reader = csv.DictReader(f)
            for i, row in enumerate(reader):
                if row["quality"] == "missing":
                    valid[i] = 0
    low, high = valid.find(b"\x01"), valid.rfind(b"\x01") + 1
    if low < 0 or high - low < 2:
        low, high = start, end = 0, n
    else:
        start, end = motion_window(folder, topics, files, n, bounds=(low, high))
        # Static margins can themselves land on an interior gap. Keep
        # additional context rather than discarding valid motion.
        while start > low and not valid[start]:
            start -= 1
        while end < high and not valid[end - 1]:
            end += 1
    info = dict(original_frames=len(grid), removed_head=start, removed_tail=len(grid)-end,
                original_origin_ns=grid[0], missing_head=low, missing_tail=n-high)
    if start or end < len(grid):
        grid = ticks(grid[start], grid[end-1])
        for key, stream in files.items():
            missing, interp = crop_csv(folder / stream["csv"], start, grid)
            stats[key].update(count=len(grid), first_ns=grid[0], last_ns=grid[-1],
                              missing=missing, interpolated=interp)
    return grid, info
