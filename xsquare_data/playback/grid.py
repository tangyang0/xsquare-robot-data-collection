"""Shared camera-anchored 30 Hz timeline. No SDK or numerical dependencies."""

from bisect import bisect_left
import math

from xsquare_data.playback.replay_limits import LIMITS

HZ = 30
NS = 1_000_000_000
MAX_GAP_NS = LIMITS.trajectory.max_gap_ms * 1_000_000


def ticks(first_ns, last_ns):
    """Round each n/30 separately, never accumulate fractional periods."""
    if last_ns < first_ns:
        raise ValueError("主相机时间回退")
    count = ((last_ns - first_ns) * HZ + NS // 2) // NS + 1
    return [first_ns + (i * NS + HZ // 2) // HZ for i in range(count)]


def bracket(stamps_ns, t_ns):
    i = bisect_left(stamps_ns, t_ns)
    if i < len(stamps_ns) and stamps_ns[i] == t_ns:
        return i, i, 0.0
    if i == 0 or i == len(stamps_ns):
        return None
    gap = stamps_ns[i] - stamps_ns[i - 1]
    if not 0 < gap <= MAX_GAP_NS:
        return None
    return i - 1, i, (t_ns - stamps_ns[i - 1]) / gap


def slerp(q1, q2, r):
    def unit(q):
        norm = math.hypot(*q)
        if len(q) != 4 or not math.isfinite(norm) or norm < 1e-12:
            raise ValueError("无效四元数")
        return [x / norm for x in q]

    a, b = unit(q1), unit(q2)
    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0:
        b = [-x for x in b]
        dot = -dot
    if dot > 0.9995:
        return unit([(1 - r) * x + r * y for x, y in zip(a, b)])
    theta = math.acos(dot)
    return unit(
        [math.sin((1 - r) * theta) * x + math.sin(r * theta) * y for x, y in zip(a, b)]
    )


def camera_grid(folder, meta):
    """Read and validate the anchor clock. Legacy fixtures may have no camera."""
    import csv

    camera = "front" if meta.get("profile") == "desktop" else "head"
    path = folder / "videos" / (camera + ".csv")
    if (
        not path.exists()
        and not meta.get("alignment")
        and camera + "_camera" not in meta.get("files", {})
    ):
        return []
    if not path.is_file() or path.resolve() != path:
        raise ValueError("主相机时间表缺失")
    with path.open(encoding="utf-8-sig") as f:
        stamps = []
        for i, row in enumerate(csv.DictReader(f)):
            stamp = int(row["source_ns"])
            if int(row["frame"]) != i or (stamps and stamp <= stamps[-1]):
                raise ValueError("主相机时间戳或帧号异常")
            stamps.append(stamp)
    if len(stamps) < 2 or len(stamps) != meta["stats"][camera + "_camera"]["count"]:
        raise ValueError("主相机记录不完整")
    if stamps[-1] - stamps[0] > (meta["seconds"] + LIMITS.trajectory.camera_overrun_ms / 1000) * NS:
        raise ValueError("主相机时间跨度异常")
    grid = ticks(stamps[0], stamps[-1])
    if meta.get("alignment"):
        a = meta["alignment"]
        if (
            a["hz"] != HZ
            or a["frames"] != len(grid)
            or grid != stamps
            or meta["time_origin_ns"] != grid[0]
        ):
            raise ValueError("主相机与共享时间轴不一致")
    return grid


def align_targets(grid, clocks, streams, aligned):
    """Source columns are independently stamped. Never extrapolate an actuator."""
    out = [[] for _ in grid]
    for stamps, stream in zip(clocks, streams, strict=True):
        if aligned and stamps != grid:
            raise ValueError("从臂与共享时间轴不一致")
        for k, t in enumerate(grid):
            pair = bracket(stamps, t)
            if pair is None:
                raise ValueError(f"从臂第 {k} 帧无有效数据，未外推")
            i, j, r = pair
            out[k].extend(
                (1 - r) * x + r * y for x, y in zip(stream[i][1], stream[j][1], strict=True)
            )
    return tuple(tuple(row) for row in out)
