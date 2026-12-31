"""Read-only replay of finalized episodes. No control or ROS dependencies."""

import csv, gzip, json, math, re, secrets, urllib.request, urllib.error
from http.cookies import SimpleCookie
from bisect import bisect_left

ID = r"20[0-9]{6}_[0-9]{6}_[0-9a-f]{4}/episode_[0-9]{6,}"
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
        root.glob("20??????_??????_????/episode_*/episode.json"), reverse=True
    ):
        ident = path.parent.relative_to(root).as_posix()
        if not re.fullmatch(ID, ident):
            continue
        try:
            m = metadata(path.parent)
            items.append(
                dict(
                    id=ident,
                    task=m["task"],
                    seconds=m["seconds"],
                    issues=len(m.get("warnings", [])),
                )
            )
        except (OSError, KeyError, ValueError, TypeError):
            continue
    return items


def nearest(rows, t):
    if not rows:
        return [None, None]
    j = bisect_left(rows, (t,))
    best = min(rows[max(j - 1, 0) : j + 1], key=lambda r: abs(r[0] - t))
    delta = round((best[0] - t) * 1000, 2)
    return [best[1] if abs(delta) <= 100 else None, delta]


def data(folder):
    from motion_replay import review

    m = metadata(folder)
    streams = []
    warnings = list(m.get("warnings", []))
    cameras = []
    for name, stats in m["stats"].items():
        streams.append([name, stats["count"], stats["hz"], stats["max_gap_ms"]])
        if stats["max_gap_ms"] > 100:
            warnings.append(name + " 间隔超过 100 ms")
    desktop = m.get("profile") == "desktop"
    views = ("front", *CAMERAS[1:]) if desktop else CAMERAS
    for name in views:
        path = "videos/" + name
        info = next(
            (v for v in m["files"].values() if v.get("video") == path + ".mp4"), {}
        )
        times = []
        fps = 0
        try:
            if not file_at(folder, path + ".mp4").stat().st_size:
                raise ValueError()
            fps = float(info["playback_fps"])
            if not 0 < fps <= 120:
                raise ValueError()
            with file_at(folder, path + ".csv").open(encoding="utf-8-sig") as f:
                for n, row in enumerate(csv.DictReader(f)):
                    t = float(row["time_s"])
                    if n != int(row["frame"]) or not math.isfinite(t):
                        raise ValueError()
                    times.append(t)
            if not times:
                raise ValueError()
            key = next(
                k for k, v in m["files"].items() if v.get("video") == path + ".mp4"
            )
            if len(times) != m["stats"][key]["count"]:
                raise ValueError()
            if any(b <= a for a, b in zip(times, times[1:])):
                warnings.append(name + " 时间戳异常，按时间排序回看")
        except (OSError, ValueError, KeyError, TypeError, StopIteration):
            warnings.append(name + " 视频或帧表异常")
            times = []
            fps = 0
        cameras.append(dict(name=name, times=times, fps=fps))
    base = next((c for c in cameras if c["times"]), None)
    if not base:
        raise ValueError("没有可回放的图像")
    timeline = sorted(base["times"])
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
            rows = []
            try:
                with file_at(folder, name).open(encoding="utf-8-sig") as f:
                    reader = csv.DictReader(f)
                    cols = [k for k in reader.fieldnames if k.endswith("_position")]
                    if len(cols) != width:
                        raise ValueError()
                    if width == 6:
                        cols.sort(
                            key=lambda x: int(
                                re.search(r"joint_?(\d+)_position$", x)[1]
                            )
                        )
                    for row in reader:
                        t = float(row["time_s"])
                        vals = [float(row[k]) for k in cols]
                        if not all(math.isfinite(x) for x in [t, *vals]):
                            continue
                        rows.append(
                            (
                                t,
                                [
                                    round(math.degrees(v) if width == 6 else v, 6)
                                    for v in vals
                                ],
                            )
                        )
                if not rows:
                    raise ValueError()
                rows.sort(key=lambda r: r[0])
                key = next(k for k, v in m["files"].items() if v["csv"] == name)
                if len(rows) != m["stats"][key]["count"]:
                    warnings.append(name + " 行数不符")
            except (OSError, ValueError, KeyError, TypeError, StopIteration):
                warnings.append(name + " 数据缺失或格式异常")
                rows = []
            samples = [nearest(rows, t) for t in timeline]
            if any(x[0] is None for x in samples):
                warnings.append(name + " 存在无对应数据的画面")
            pair.append(samples)
        signals.append(pair)
    return dict(
        task=m["task"],
        seconds=m["seconds"],
        warnings=list(dict.fromkeys(warnings)),
        streams=streams,
        cameras=cameras,
        timeline=timeline,
        signals=signals,
        profile=m.get("profile", "wheeled"),
        leader="master_left_arm" in m["files"],
        motion="桌面采集模式仅回放数据" if desktop else review(folder),
    )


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
    match = ROUTE.fullmatch(h.path)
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
        not ROUTE.fullmatch(h.path)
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
