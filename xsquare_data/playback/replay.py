"""Read-only replay of finalized episodes. No control or ROS dependencies."""

import csv
import gzip
import json
import math
import re
import secrets
import urllib.error
import urllib.request
from urllib.parse import unquote
from bisect import bisect_left
from http.cookies import SimpleCookie

from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.playback.grid import HZ, bracket, ticks

from xsquare_data.recording.layout import ID, records

def route(path):
    if "?" in path or "#" in path or re.search(r"%2[fF]|%5[cC]",path):
        return None
    try:
        return ROUTE.fullmatch(unquote(path,errors="strict"))
    except UnicodeError:
        return None


ROUTE = re.compile(
    r"/review/(?:list|(" + ID + r")/(data|front|head|left_wrist|right_wrist))"
)
CAMERAS = ("head", "left_wrist", "right_wrist")
ROLES = ("leader/left", "follower/left", "leader/right", "follower/right")


def file_at(base, name):
    path = base / name
    if not path.is_file() or path.resolve() != path:
        raise FileNotFoundError(name)
    return path


def metadata(folder):
    meta = json.loads(file_at(folder, "episode.json").read_text())
    if meta.get("state") != "saved":
        raise FileNotFoundError()
    return meta


def history(root):
    items = []
    for path in sorted(
        records(root), reverse=True
    ):
        ident = path.parent.relative_to(root).as_posix()
        if not re.fullmatch(ID, ident):
            continue
        try:
            m = metadata(path.parent)
            items.append(
                {
                    "id": ident,
                    "date": ident.split("/")[0] if ident.count("/")==2 else f"{ident[:4]}-{ident[4:6]}-{ident[6:8]}",
                    "task": m["task"],
                    "number": m.get("task_number"),
                    "origin": m.get("time_origin_ns", 0),
                    "seconds": m["seconds"],
                    "issues": len(m.get("warnings", [])),
                }
            )
        except (OSError, KeyError, ValueError, TypeError):
            continue
    # Legacy folder IDs count attempts across tasks. Keep them as immutable keys.
    counts = {}
    for item in sorted(reversed(items), key=lambda x: x["origin"]):
        task = item["task"]
        item["number"] = item["number"] or counts.get(task, 0) + 1
        counts[task] = max(counts.get(task, 0), item["number"])
    return sorted(items, key=lambda x: x["origin"], reverse=True)


def nearest(rows, t):
    if not rows:
        return [None, None]
    j = bisect_left(rows, (t,))
    best = min(rows[max(j - 1, 0) : j + 1], key=lambda r: abs(r[0] - t))
    delta = round((best[0] - t) * 1000, 2)
    return [best[1] if abs(delta) <= LIMITS.trajectory.max_gap_ms else None, delta]


def stamp(row, origin):
    if row.get("source_ns"):
        return int(row["source_ns"])
    return origin + round(float(row["time_s"]) * 1_000_000_000)


def mapped_samples(rows, targets, video=False):
    """Legacy CSVs only. Keep the original MP4 index even after sorting."""
    from xsquare_data.recording.align_export import nearest as nearest_camera

    rows.sort(key=lambda row: row[0])
    stamps = [row[0] for row in rows]
    match = nearest_camera if video else bracket
    for t in targets:
        bounds = match(stamps, t) if stamps else None
        if bounds is None:
            yield None, None
            continue
        i, j, r = bounds
        k = i if t - stamps[i] <= stamps[j] - t else j
        a, b = rows[i][1], rows[j][1]
        if video:
            value = rows[k][1]
        elif a is None or b is None:
            value = None
        else:
            value = [x + r * (y - x) for x, y in zip(a, b)]
        yield value, round((stamps[k] - t) / 1e6, 2)


def valid_sample(row):
    return row.get("valid", "1") == "1" and row.get("quality") != "missing"


def sample_delta(row):
    if not row.get("raw_source_ns") or not row.get("source_ns"):
        return 0
    t = int(row["source_ns"])
    offsets = [
        int(row[k]) - t for k in ("raw_source_ns", "raw_source_end_ns") if row.get(k)
    ]
    return round(min(offsets, key=abs) / 1e6, 2)


def camera(folder, m, name, aligned, warnings):
    path = "videos/" + name
    key = next(k for k, v in m["files"].items() if v.get("video") == path + ".mp4")
    fps = HZ if aligned else float(m["files"][key]["playback_fps"])
    if not 0 < fps <= 120 or not file_at(folder, path + ".mp4").stat().st_size:
        raise ValueError()
    rows = []
    with file_at(folder, path + ".csv").open(encoding="utf-8-sig") as f:
        for n, row in enumerate(csv.DictReader(f)):
            if n != int(row["frame"]):
                raise ValueError()
            valid = valid_sample(row) and row.get("raw_frame", "0") != ""
            if aligned:
                rows.append(n if valid and row.get("source_ns") else None)
            else:
                rows.append(
                    (stamp(row, m.get("time_origin_ns", 0)), n if valid else None)
                )
    if not rows or len(rows) != m["stats"][key]["count"]:
        raise ValueError()
    if aligned and len(rows) != m["alignment"]["frames"]:
        raise ValueError()
    if not aligned and any(b[0] <= a[0] for a, b in zip(rows, rows[1:])):
        warnings.append(name + " 时间戳异常，按时间排序回看")
    return rows, fps


def feedback(folder, m, name, width, targets, aligned, warnings):
    key = next(k for k, v in m["files"].items() if v.get("csv") == name)
    rows = []
    with file_at(folder, name).open(encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        cols = [k for k in reader.fieldnames if k.endswith("_position")]
        if len(cols) != width:
            raise ValueError()
        if width == 6:

            def joint_number(col):
                match = re.search(r"joint_?(\d+)_position$", col)
                if not match:
                    raise ValueError()
                return int(match[1])

            cols.sort(key=joint_number)
        for row in reader:
            t = int(row["frame"]) if aligned else stamp(row, m.get("time_origin_ns", 0))
            values = None
            if (
                valid_sample(row)
                and all(row[k] for k in cols)
                and (not aligned or row.get("source_ns"))
            ):
                vals = [float(row[k]) for k in cols]
                if all(map(math.isfinite, vals)):
                    values = vals
            rows.append((t, (values, sample_delta(row)) if aligned else values))
    if len(rows) != m["stats"][key]["count"]:
        warnings.append(name + " 行数不符")
    if aligned:
        by_frame = dict(rows)
        if len(by_frame) != len(rows) or any(
            not 0 <= i < len(targets) for i in by_frame
        ):
            raise ValueError()
        samples = (by_frame.get(i, (None, None)) for i in range(len(targets)))
    else:
        samples = mapped_samples(rows, targets)
    return [
        [[round(math.degrees(x) if width == 6 else x, 6) for x in vals], delta]
        if vals is not None
        else [None, None]
        for vals, delta in samples
    ]


def data(folder):
    from xsquare_data.playback.motion_replay import review

    m = metadata(folder)
    streams = []
    warnings = list(m.get("warnings", []))
    cameras = []
    for name, stats in m["stats"].items():
        streams.append([name, stats["count"], stats["hz"], stats["max_gap_ms"]])
        if stats["max_gap_ms"] > LIMITS.trajectory.max_gap_ms:
            warnings.append(name + f" 间隔超过 {LIMITS.trajectory.max_gap_ms} ms")
    desktop = m.get("profile") == "desktop"
    views = ("front", *CAMERAS[1:]) if desktop else CAMERAS
    aligned = "alignment" in m
    if aligned:
        alignment = m["alignment"]
        if alignment["hz"] != HZ or alignment["frames"] < 1:
            raise ValueError("无效的对齐参数")
        targets = range(alignment["frames"])
    for name in views:
        try:
            rows, fps = camera(folder, m, name, aligned, warnings)
        except (OSError, ValueError, KeyError, TypeError, StopIteration, OverflowError):
            if not aligned and name == views[0]:
                raise ValueError("无法确定主摄像头时间轴")
            warnings.append(name + " 视频或帧表异常")
            cameras.append({"name": name, "frames": [], "fps": 0})
            continue
        if aligned:
            frames = rows
        else:
            if name == views[0]:
                last = rows[-1][0]
                targets = ticks(rows[0][0], last)
            frames = [f for f, _ in mapped_samples(rows, targets, video=True)]
        if None in frames:
            warnings.append(name + " 存在缺失画面")
        cameras.append({"name": name, "frames": frames, "fps": fps})
    if not any(any(f is not None for f in c["frames"]) for c in cameras):
        raise ValueError("没有可回放的图像")
    timeline = [i / HZ for i in range(len(targets))]
    signals = []
    for side in ROLES:
        pair = []
        if (
            desktop
            and side.startswith("leader/")
            and "master_left_arm" not in m["files"]
        ):
            signals.append([[[None, None] for _ in timeline] for _ in range(2)])
            continue
        for kind, width in [("arm", 6), ("gripper", 1)]:
            name = side + "_" + kind + ".csv"
            try:
                samples = feedback(folder, m, name, width, targets, aligned, warnings)
            except (
                OSError,
                ValueError,
                KeyError,
                TypeError,
                StopIteration,
                OverflowError,
            ):
                warnings.append(name + " 数据缺失或格式异常")
                samples = [[None, None] for _ in timeline]
            if any(x[0] is None for x in samples):
                warnings.append(name + " 存在无对应数据的画面")
            pair.append(samples)
        signals.append(pair)
    return {
        "task": m["task"],
        "seconds": timeline[-1],
        "hz": HZ,
        "aligned": aligned,
        "warnings": list(dict.fromkeys(warnings)),
        "streams": streams,
        "cameras": cameras,
        "timeline": timeline,
        "signals": signals,
        "end_pose": bool(desktop and aligned and all(
            side + "_arm_pose" in m["files"] for side in ("left", "right"))),
        "profile": m.get("profile", "wheeled"),
        "leader": "master_left_arm" in m["files"],
        "motion": "真机复现前需检查起点、控制权和路径" if desktop else review(folder),
    }


def byte_range(header, size):
    if not header:
        return 0, size - 1
    m = re.fullmatch(r"bytes=(\d*)-(\d*)", header)
    if not m or not any(m.groups()):
        raise ValueError()
    a, b = m.groups()
    start = int(a) if a else max(0, size - int(b))
    end = min(size - 1, int(b)) if a and b else size - 1
    if not 0 <= start <= end < size:
        raise ValueError()
    return start, end


def serve(h, root, key, busy):
    match = route(h.path)
    if not match or not secrets.compare_digest(h.headers.get("Authorization", ""), key):
        return h.send_error(403)
    return read_response(h, root, match, busy)


def read_response(h, root, match, busy):
    ident, action = match.groups()
    if busy():
        return h.send_error(409)
    try:
        if action in (*CAMERAS, "front"):
            with file_at(root / ident, "videos/" + action + ".mp4").open("rb") as f:
                size = f.seek(0, 2)
                header = h.headers.get("Range")
                try:
                    a, b = byte_range(header, size)
                except ValueError:
                    h.send_response(416)
                    h.send_header("Content-Range", f"bytes */{size}")
                    h.end_headers()
                    return
                f.seek(a)
                left = b - a + 1
                h.send_response(206 if header else 200)
                if header:
                    h.send_header("Content-Range", f"bytes {a}-{b}/{size}")
                h.send_header("Content-Type", "video/mp4")
                h.send_header("Accept-Ranges", "bytes")
                h.send_header("Content-Length", str(left))
                h.end_headers()
                while left and not busy():
                    block = f.read(min(65536, left))
                    if not block:
                        break
                    h.wfile.write(block)
                    left -= len(block)
                return
        obj = history(root) if not ident else data(root / ident)
        buf = gzip.compress(
            json.dumps(
                obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")
            ).encode(),
            compresslevel=2,
        )
    except (BrokenPipeError, ConnectionResetError, TimeoutError):
        return
    except (FileNotFoundError, ValueError, KeyError, TypeError):
        return h.send_error(422)
    h.send_response(200)
    h.send_header("Content-Encoding", "gzip")
    h.send_header("Content-Type", "application/json; charset=utf-8")
    h.send_header("Content-Length", str(len(buf)))
    h.end_headers()
    h.wfile.write(buf)


def proxy(h, opener, key, token, base_url):
    cookie = SimpleCookie(h.headers.get("Cookie", ""))
    if (
        not route(h.path)
        or "review" not in cookie
        or not secrets.compare_digest(cookie["review"].value, token)
    ):
        return h.send_error(403)
    headers = {"Authorization": key}
    if h.headers.get("Range"):
        headers["Range"] = h.headers["Range"]
    req = urllib.request.Request(base_url + h.path, headers=headers)
    try:
        res = opener.open(req, timeout=30)
    except urllib.error.HTTPError as e:
        return h.send_error(e.code)
    except OSError:
        return h.send_error(503)
    with res:
        h.send_response(res.status)
        for name in (
            "Content-Length",
            "Content-Range",
            "Content-Type",
            "Content-Encoding",
            "Accept-Ranges",
        ):
            if res.headers.get(name):
                h.send_header(name, res.headers[name])
        h.send_header("Cache-Control", "private, no-store")
        h.send_header("Cross-Origin-Resource-Policy", "same-origin")
        h.end_headers()
        try:
            while block := res.read(65536):
                h.wfile.write(block)
        except OSError:
            return
