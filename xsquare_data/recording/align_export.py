"""Build a synchronized view of a raw episode inside the export staging area."""

import csv
import itertools
import math
from bisect import bisect_left

from xsquare_data.playback.grid import HZ, MAX_GAP_NS, bracket, slerp, ticks


def nearest(stamps, t):
    i = bisect_left(stamps, t)
    if i and (i == len(stamps) or t - stamps[i - 1] <= stamps[i] - t):
        i -= 1
    if abs(t - stamps[i]) <= MAX_GAP_NS // 2:
        return i, i, 0.0


def interpolate(cols, a, b, r):
    """Return payload including frame IDs. Empty optional ROS arrays stay empty."""
    values = []
    for col, x, y in zip(cols, a, b):
        if col in ("frame_id", "child_frame_id"):
            if x != y:
                raise ValueError("coordinate frame changed")
            values.append(x)
        elif not x or not y:
            values.append("")
        else:
            v = (1 - r) * float(x) + r * float(y)
            if not math.isfinite(v):
                raise ValueError("nonfinite sample")
            values.append(v)
    if "qx" in cols:
        q = cols.index("qx")
        values[q : q + 4] = slerp(
            list(map(float, a[q : q + 4])), list(map(float, b[q : q + 4])), r
        )
    return values


def align_csv(src, dst, grid, camera):
    dst.parent.mkdir(exist_ok=True)
    selected = []
    missing = interpolated = 0
    with (
        src.open(encoding="utf-8-sig", newline="") as f,
        dst.open("w", encoding="utf-8-sig", newline="") as output,
    ):
        rows = csv.reader(f)
        header = next(rows)
        k = header.index("source_ns")
        cols = header[k + 2 :]
        stamps = [int(row[k]) for row in rows]
        f.seek(0)
        next(rows)
        # Keep only the current bracket in memory for high-rate streams.
        if any(a > b for a, b in itertools.pairwise(stamps)):
            rows = iter(sorted(rows, key=lambda row: int(row[k])))
            stamps.sort()
        writer = csv.writer(output)
        writer.writerow(
            [
                "frame",
                "time_s",
                "source_ns",
                "raw_source_ns",
                "raw_source_end_ns",
                "received_ns",
                "received_end_ns",
                "quality",
            ]
            + (["raw_frame"] if camera else [])
            + cols
        )
        index = -1
        prev = cur = None
        for frame, t in enumerate(grid):
            match = nearest(stamps, t) if camera else bracket(stamps, t)
            prefix = [frame, f"{frame / HZ:.9f}", t]
            payload = None
            if match is not None:
                i, j, r = match
                while index < j:
                    prev, cur = cur, next(rows)
                    index += 1
                a = cur if i == j else prev
                if camera:
                    payload = [int(a[0]), *a[k + 2 :]]
                else:
                    try:
                        payload = interpolate(cols, a[k + 2 :], cur[k + 2 :], r)
                    except ValueError:
                        pass
            if payload is None:
                missing += 1
                writer.writerow(
                    prefix + ["", "", "", "", "missing"] + [""] * (len(cols) + camera)
                )
                if camera:
                    selected.append(None)
                continue
            quality = "exact"
            if camera:
                selected.append(payload[0])
                if stamps[i] != t:
                    quality = "nearest"
            elif i != j:
                interpolated += 1
                quality = "interpolated"
            writer.writerow(
                prefix + [stamps[i], stamps[j], a[k + 1], cur[k + 1], quality] + payload
            )
    return selected, missing, interpolated


def align_video(src, dst, offsets, selected, encode, ff):
    # Select original JPEG bytes by offset, avoiding another lossy H.264 decode.
    blank = None
    if None in selected:
        black = dst.with_suffix(".jpg")
        ff(
            "-threads",
            "1",
            "-f",
            "mjpeg",
            "-i",
            str(src),
            "-frames:v",
            "1",
            "-filter_threads",
            "1",
            "-vf",
            "drawbox=color=black:t=fill",
            "-threads",
            "1",
            "-update",
            "1",
            str(black),
        )
        blank = black.read_bytes()
        black.unlink()

    def frames():
        with src.open("rb") as raw:
            for i in selected:
                if i is None:
                    yield blank
                    continue
                start, end = offsets[i], offsets[i + 1]
                if raw.tell() != start:
                    raw.seek(start)
                frame = raw.read(end - start)
                if len(frame) != end - start:
                    raise ValueError("Incomplete JPEG frame")
                yield frame

    encode(frames(), dst, HZ, len(selected))


def align(raw, offsets, out, dest, encode, ff):
    from .trim import trim_aligned

    master = raw["topics"][0][0]
    main = raw["stats"][master]
    warnings = list(raw["warnings"])
    if (not main["count"] or main["last_ns"] < main["first_ns"] or
            main["last_ns"]-main["first_ns"] > (raw["seconds"]+.25)*1e9):
        warnings.append("主相机缺失或时间回退，无法对齐，仅保留原始记录")
        # No grid is possible. Publish only one explicitly unaligned set.
        files = raw["files"]
        for name, info in files.items():
            dst = out / info["csv"]
            dst.parent.mkdir(parents=True, exist_ok=True)
            (out / "raw" / info["csv"]).rename(dst)
            if "video" in info:
                src = (out / "raw" / info["video"]).with_suffix(".mjpg")
                encode(src, out / info["video"], info["playback_fps"], raw["stats"][name]["count"])
        return dict(
            raw,
            path=str(dest),
            files=files,
            warnings=warnings,
            alignment={
                "hz": HZ,
                "frames": 0,
                "camera": master,
                "status": "unavailable",
            },
        )

    grid = ticks(main["first_ns"], main["last_ns"])
    n = len(grid)
    gap = round(max((b - a for a, b in itertools.pairwise(grid)), default=0) / 1e6, 3)
    stats, files, cameras = {}, {}, {}
    for name, original in raw["stats"].items():
        if not original["count"]:
            stats[name] = dict(original, hz=0, missing=n)
            warnings.append(name + " 无原始数据")
            continue
        info = files[name] = dict(raw["files"][name])
        camera = "video" in info
        dst = out / info["csv"]
        selected, missing, interpolated = align_csv(
            out / "raw" / info["csv"], dst, grid, camera
        )
        if camera:
            cameras[name] = selected
            info["playback_fps"] = HZ
        stats[name] = {
            "count": n,
            "hz": HZ,
            "first_ns": grid[0],
            "last_ns": grid[-1],
            "max_gap_ms": gap,
            "missing": missing,
            "interpolated": interpolated,
            "duplicates": 0,
            "backwards": 0,
            "nonfinite_rows": 0,
        }

    grid, trim = trim_aligned(out, raw["topics"], files, stats, grid)
    n = len(grid)
    for name, st in stats.items():
        if name not in files:
            st["missing"] = n
        elif st["missing"]:
            warnings.append(f"{name} 对齐缺失 {st['missing']}/{n} 帧")
    for name, selected in cameras.items():
        video = files[name]["video"]
        src = (out / "raw" / video).with_suffix(".mjpg")
        start = trim["removed_head"]
        align_video(src, out / video, offsets[name], selected[start:start+n], encode, ff)
    units = dict(
        raw["units"],
        time_s="seconds from first retained primary camera frame",
        source_ns="aligned ROS nanoseconds",
        raw_source_ns="first source ROS nanoseconds",
        raw_source_end_ns="last source ROS nanoseconds",
        received_end_ns="last source receipt nanoseconds",
        video="30 FPS, zero-based frame; missing images are black",
    )
    return dict(
        raw,
        path=str(dest),
        stats=stats,
        files=files,
        warnings=sorted(set(warnings)),
        units=units,
        time_origin_ns=grid[0],
        seconds=(n - 1) / HZ,
        alignment={
            "hz": HZ,
            "frames": n,
            "trim": trim,
            "camera": master,
            "max_gap_ns": MAX_GAP_NS,
            "max_camera_offset_ns": MAX_GAP_NS // 2,
        },
    )
