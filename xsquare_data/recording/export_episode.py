"""Export the selected ROS streams into ordinary CSV and H.264 files."""

import csv, json, struct, os, sys, subprocess, shutil
from pathlib import Path
from contextlib import ExitStack, contextmanager
from concurrent.futures import ThreadPoolExecutor
from xsquare_data.recording.topics import topics, canonical

from xsquare_data.paths import ROOT

FFMPEG = ROOT / "bin" / "ffmpeg"
if not FFMPEG.is_file():
    FFMPEG = shutil.which("ffmpeg") or FFMPEG
FILES = [
    "videos/head",
    "videos/left_wrist",
    "videos/right_wrist",
    "robot/head",
    "robot/lift",
    "robot/odometry",
]
for side in ("left", "right"):
    for role in ("follower", "leader"):
        FILES.extend(f"{role}/{side}_{part}" for part in ("arm", "gripper", "arm_pose"))
    FILES.extend([f"follower/{side}_wrench", f"follower/{side}_wrench_world"])
HEADER = struct.Struct("<BQQI")
POSE = "x_m y_m z_m qx qy qz qw".split()
COV = [f"{i}_{j}" for i in range(6) for j in range(6)]


class CDR:
    def __init__(self, b):
        if b[:2] != b"\x00\x01":
            raise ValueError("Unsupported ROS CDR byte order")
        self.b = b
        self.pos = 12

    def size(self):
        self.pos = (self.pos + 3) & ~3
        n = struct.unpack_from("<I", self.b, self.pos)[0]
        self.pos += 4
        if n > len(self.b):
            raise ValueError("Invalid CDR field size")
        return n

    def blob(self):
        n = self.size()
        self.pos += n
        return self.b[self.pos - n : self.pos]

    def string(self):
        return self.blob()[:-1].decode()

    def doubles(self, n):
        if not n:
            return ()
        self.pos = ((self.pos + 3) & ~7) + 4
        values = struct.unpack_from("<%dd" % n, self.b, self.pos)
        self.pos += 8 * n
        return values


def decode(i, b, schema=topics):
    r = CDR(b)
    frame = r.string()
    kind = schema[i][2]
    jpeg = None
    if kind == "CompressedImage":
        fmt = r.string()
        jpeg = r.blob()
        jpeg = jpeg[: jpeg.rfind(bytes.fromhex("ffd9")) + 2]
        if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
            raise ValueError("Invalid JPEG")
        cols = ["format"]
        values = [fmt]
    elif kind == "JointState":
        names = [r.string() for _ in range(r.size())]
        if not names or len(set(names)) != len(names):
            raise ValueError("Invalid joint names")
        cols = []
        values = []
        for field in ("position", "velocity", "effort"):
            vec = r.doubles(r.size())
            if len(vec) not in (0, len(names)):
                raise ValueError("Joint array mismatch")
            if (schema[i][0] in ("master_left_gripper", "master_right_gripper")
                    and field != "position" and not vec):
                continue
            cols.extend(name + "_" + field for name in names)
            values.extend(vec or [""] * len(names))
    elif kind == "PoseStamped":
        cols = POSE
        values = r.doubles(7)
    elif kind == "WrenchStamped":
        cols = "fx_N fy_N fz_N tx_Nm ty_Nm tz_Nm".split()
        values = r.doubles(6)
    elif kind == "Odometry":
        cols = (
            ["child_frame_id"]
            + POSE
            + ["pose_cov_" + x for x in COV]
            + "vx_m_s vy_m_s vz_m_s wx_rad_s wy_rad_s wz_rad_s".split()
            + ["twist_cov_" + x for x in COV]
        )
        values = [r.string(), *r.doubles(85)]
    else:
        raise ValueError(kind)
    if not 0 <= len(b) - r.pos <= 3:
        raise ValueError(f"CDR size mismatch on stream {i}")
    return cols, [frame, *values], jpeg


def sync_dir(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_json(path, obj):
    p = path.with_suffix(".writing")
    with p.open("w") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.flush()
        os.fsync(f.fileno())
    p.replace(path)
    sync_dir(path.parent)


def queued(path, allow_truncated_tail=False):
    with path.open("rb") as f:
        while header := f.read(HEADER.size):
            if len(header) != HEADER.size and allow_truncated_tail:
                break
            i, t, recv, n = HEADER.unpack(header)
            if n > 16000000 or i >= len(topics):
                raise ValueError("Invalid sample header")
            b = f.read(n)
            if len(b) != n and allow_truncated_tail:
                break
            if len(b) != n:
                raise EOFError("Incomplete sample")
            yield i, t, recv, b


def ff(*args, stdin=None):
    p = subprocess.run(
        [
            "nice",
            "-n",
            "10",
            str(FFMPEG),
            "-nostdin",
            "-hide_banner",
            "-loglevel",
            "error",
            "-xerror",
            *args,
        ],
        stdin=stdin,
        capture_output=True,
        text=True,
        timeout=3600,
    )
    if p.returncode:
        raise RuntimeError("FFmpeg " + p.stderr[-500:])
    return p.stdout


def verify_video(path, count):
    log = ff(
        "-threads",
        "2",
        "-i",
        str(path),
        "-map",
        "0:v:0",
        "-fps_mode",
        "passthrough",
        "-progress",
        "pipe:1",
        "-f",
        "null",
        "-",
    )
    n = int(
        [line.split("=")[1] for line in log.splitlines() if line.startswith("frame=")][
            -1
        ]
    )
    if n != count:
        raise ValueError(f"{path.name}: decoded {n}, expected {count}")


def convert(rows, meta, dest):
    if dest.exists():
        raise FileExistsError(dest)
    staging = dest.with_name(".build-" + dest.name)
    staging.mkdir(mode=0o700)
    try:
        _convert(rows, canonical(meta), staging, dest)
        for p in staging.rglob("*"):
            if p.is_file():
                with p.open("rb") as f:
                    os.fsync(f.fileno())
            elif p.is_dir():
                sync_dir(p)
        sync_dir(staging)
        staging.rename(dest)
        sync_dir(dest.parent)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise


@contextmanager
def jpeg_input(src):
    if isinstance(src, (str, os.PathLike)):
        yield str(src), None
        return

    # The OS pipe provides backpressure. On FFmpeg failure close the reader
    # before joining the producer so a blocked write cannot stall recovery.
    def feed(writer):
        with writer:
            for frame in src:
                writer.write(frame)

    with ThreadPoolExecutor(max_workers=1) as pool:
        reader, writer = os.pipe()
        with os.fdopen(reader, "rb") as pipe:
            producer = pool.submit(feed, os.fdopen(writer, "wb"))
            yield "pipe:0", pipe
        producer.result()


def encode_video(src, mp4, rate, n):
    with jpeg_input(src) as (source, pipe):
        ff(
            "-threads",
            "1",
            "-f",
            "mjpeg",
            "-framerate",
            f"{rate:.8f}",
            "-i",
            source,
            "-an",
            "-filter_threads",
            "1",
            "-vf",
            "settb=1/1000000,setpts=N*1000000/" + f"{rate:.8f}",
            "-r",
            f"{rate:.8f}",
            "-c:v",
            "libx264",
            "-threads",
            "2",
            "-preset",
            "veryfast",
            "-crf",
            "18",
            "-pix_fmt",
            "yuv420p",
            "-fps_mode",
            "cfr",
            "-movflags",
            "+faststart",
            str(mp4),
            stdin=pipe,
        )
    verify_video(mp4, n)


def _convert(rows, meta, out, dest):
    from xsquare_data.recording.align_export import align

    raw = out / "raw"
    raw.mkdir()
    offsets = {}
    original = export_raw(rows, meta, raw, dest / "raw", offsets)
    aligned = align(original, offsets, out, dest, encode_video, ff)
    if meta.get("keep_raw_data"):
        # Keep the original JPEG bitstream without a second lossy encode.
        # The unaligned fallback moves its CSV files to the episode root.
        streams = {}
        for name, item in original["files"].items():
            info = streams[name] = dict(item)
            if not (raw / info["csv"]).exists():
                os.link(out / info["csv"], raw / info["csv"])
            if "video" in info:
                info["video"] = str(Path(info["video"]).with_suffix(".mjpg"))
                info.pop("playback_fps", None)
                info["jpeg_offsets_bytes"] = offsets[name]
        manifest = dict(original, files=streams, encoding="UTF-8 CSV + MJPEG",
                        units=dict(original["units"], video="source JPEG order, see source_ns"))
        atomic_json(raw / "manifest.json", manifest)
        aligned["raw_manifest"] = "raw/manifest.json"
    else:
        shutil.rmtree(raw)
    atomic_json(out / "episode.json", aligned)


def export_raw(rows, meta, out, dest, offsets):
    schema = meta["topics"]
    paths = {name: path for (name, _, _), path in zip(topics, FILES)}
    paths["front_camera"] = "videos/front"
    filenames = [paths[key] for key, _, _ in schema]
    counts = [0] * len(schema)
    origin = min(
        (v["first_ns"] for v in meta["stats"].values() if v["count"]), default=None
    )
    if origin is None:
        raise ValueError("没有有效样本")
    previous = {}
    duplicates = [0] * len(schema)
    backwards = [0] * len(schema)
    starts = {}
    ends = {}
    worst = [0] * len(schema)
    import math

    invalid = [0] * len(schema)
    writers = {}
    headers = {}
    images = {}
    files = {}
    with ExitStack() as stack:
        for i, ts, recv, b in rows:
            if i in previous:
                duplicates[i] += ts == previous[i]
                backwards[i] += ts < previous[i]
            previous[i] = ts
            starts.setdefault(i, recv)
            if i in ends:
                worst[i] = max(worst[i], recv - ends[i])
            ends[i] = recv
            path = out / (filenames[i] + ".csv")
            cols, data, jpeg = decode(i, b, schema)
            if any(isinstance(x, float) and not math.isfinite(x) for x in data):
                invalid[i] += 1
            if i not in writers:
                path.parent.mkdir(exist_ok=True)
                writers[i] = csv.writer(
                    stack.enter_context(
                        path.open("w", encoding="utf-8-sig", newline="")
                    )
                )
                headers[i] = cols
                writers[i].writerow(
                    (["frame"] if i < 3 else [])
                    + ["time_s", "source_ns", "received_ns", "frame_id"]
                    + cols
                )
                files[schema[i][0]] = dict(
                    topic=schema[i][1], csv=filenames[i] + ".csv"
                )
                if i < 3:
                    images[i] = stack.enter_context(
                        path.with_suffix(".mjpg").open("wb")
                    )
            if headers[i] != cols:
                raise ValueError("Joint names changed mid-episode")
            if i < 3:
                offsets.setdefault(schema[i][0], [0]).append(
                    images[i].tell() + len(jpeg)
                )
                images[i].write(jpeg)
            writers[i].writerow(
                ([counts[i]] if i < 3 else [])
                + [f"{(ts - origin) / 1e9:.9f}", ts, recv, *data]
            )
            counts[i] += 1
    for i, (name, *_) in enumerate(schema):
        st = meta["stats"][name]
        n = counts[i]
        if n != st["count"]:
            raise ValueError("Sample count mismatch: " + name)
        st.update(
            duplicates=duplicates[i],
            backwards=backwards[i],
            nonfinite_rows=invalid[i],
            max_receive_gap_ms=round(worst[i] / 1e6, 3),
        )
        if n:
            st.update(
                start_lag_ms=round((starts[i] - min(starts.values())) / 1e6, 3),
                end_lag_ms=round((max(ends.values()) - ends[i]) / 1e6, 3),
            )
            if (
                max(st["start_lag_ms"], st["end_lag_ms"], st["max_receive_gap_ms"])
                > 250
            ):
                meta["warnings"].append(name + " 接收中断或首尾缺失超过250毫秒")
        if backwards[i] or duplicates[i]:
            meta["warnings"].append(name + " 时间戳重复或回退")
        if invalid[i]:
            meta["warnings"].append(name + " 含非有限值")
        if i >= 3 or not n:
            continue
        rate = (
            (n - 1) * 1e9 / (st["last_ns"] - st["first_ns"])
            if n > 1 and st["last_ns"] > st["first_ns"]
            else 30
        )
        if not 0.1 <= rate <= 120:
            rate = 30
            meta["warnings"].append(name + " 时间范围异常，视频按30 Hz播放")
        files[name].update(video=filenames[i] + ".mp4", playback_fps=rate)
    meta["warnings"] = sorted(set(meta["warnings"]))
    m = dict(
        meta,
        version=2,
        state="saved",
        path=str(dest),
        files=files,
        encoding="UTF-8 CSV + H.264 MP4",
        time_origin_ns=origin,
        units={
            "time_s": "seconds from earliest source timestamp",
            "source_ns": "ROS header nanoseconds",
            "received_ns": "robot receipt nanoseconds",
            "arm_head_position": "rad",
            "arm_head_velocity": "rad/s",
            "lift_position": "m",
            "gripper": "ROS JointState native units",
            "effort": "ROS JointState native units",
            "video": "constant mean frame rate; frame index starts at 0, use CSV source_ns for alignment",
        },
    )
    return m


def migrate(src, dest):
    import sqlite3

    meta = json.loads((src / "episode.json").read_text())
    if meta.get("state") != "saved":
        raise ValueError("Episode is not finalized")
    con = sqlite3.connect(
        (src / "raw.sqlite").resolve().as_uri() + "?mode=ro", uri=True
    )
    try:
        convert(
            con.execute(
                "SELECT topic,source_ns,received_ns,cdr FROM samples ORDER BY rowid"
            ),
            meta,
            dest,
        )
    finally:
        con.close()


if __name__ == "__main__":
    migrate(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
