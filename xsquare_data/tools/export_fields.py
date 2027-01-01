"""Lossless episode attachments and a union of aligned numerical features."""
import csv
import math
import shutil
from contextlib import ExitStack
from pathlib import Path

from xsquare_data.playback.replay import file_at
from .dataset import STREAMS

CLOCK = ("source_ns", "raw_source_ns", "raw_source_end_ns", "received_ns", "received_end_ns")
QUALITY = {"missing": 0, "exact": 1, "nearest": 2, "interpolated": 3}
TEXT = {"frame_id", "child_frame_id", "format", "frame", "time_s"}


def local_file(folder, name):
    if Path(name).is_absolute() or ".." in Path(name).parts:
        raise ValueError("无效记录路径")
    return file_at(folder, name)


def archive(folder, meta, target):
    names = {"episode.json"}
    for info in meta["files"].values():
        names.update(info[k] for k in ("csv", "video") if k in info)
    raw = folder / "raw"
    if raw.is_symlink():
        raise ValueError("原始记录目录不能是链接")
    if raw.is_dir():
        for p in raw.rglob("*"):
            if p.is_symlink():
                raise ValueError("原始记录不能是链接")
            if p.is_file():
                names.add(str(p.relative_to(folder)))
    for name in sorted(names):
        src = local_file(folder, name)
        dst = target / name
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst)


def group(key, column):
    # Old recordings can contain placeholder zeros. Keep their originals
    # in the archive, but don't restore these features in a mixed dataset.
    if key in ("master_left_gripper", "master_right_gripper") and column.endswith(("_velocity", "_effort")):
        return None
    if column in TEXT:
        return None
    if column in CLOCK or column in ("raw_frame", "quality"):
        return column
    if column.endswith("_position") and key in STREAMS:
        return "position"  # full precision alongside the two standard float32 vectors
    if column.endswith("_velocity"):
        return "velocity"
    if column.endswith("_effort"):
        return "effort"
    if key.endswith("_arm_pose"):
        return "end_pose"
    return "auxiliary"


def schema(items):
    groups = {}
    for _, folder, meta in items:
        for key, info in meta["files"].items():
            with local_file(folder, info["csv"]).open(encoding="utf-8-sig", newline="") as f:
                for col in next(csv.reader(f)):
                    name = group(key, col)
                    if name:
                        groups.setdefault(name, {})[key, col] = None
    features = {}
    for name, fields in groups.items():
        cols = [key + "." + col for key, col in fields]
        dtype = "int64" if name in CLOCK + ("raw_frame", "quality") else "float64"
        features["observation."+name] = dict(dtype=dtype, shape=(len(cols),), names=cols)
        features["observation.valid_"+name] = dict(dtype="int64", shape=(len(cols),), names=cols)
    return groups, features


def extra_frames(folder, meta, groups, features):
    import numpy as np

    with ExitStack() as stack:
        readers = {}
        for key, info in meta["files"].items():
            f = stack.enter_context(local_file(folder, info["csv"]).open(encoding="utf-8-sig", newline=""))
            readers[key] = csv.DictReader(f)
        for i, batch in enumerate(zip(*readers.values(), strict=True)):
            rows = dict(zip(readers, batch))
            for key, row in rows.items():
                if int(row["frame"]) != i or int(row["source_ns"]) != meta["time_origin_ns"] + (i*10**9+15)//30:
                    raise ValueError(f"{key} 第 {i} 帧时间轴不符")
            result = {}
            for name, fields in groups.items():
                data_key = "observation." + name
                dtype = features[data_key]["dtype"]
                values = np.zeros(len(fields), dtype=dtype)
                valid = np.zeros(len(fields), dtype="int64")
                for j, (key, col) in enumerate(fields):
                    row = rows.get(key, {})
                    raw = row.get(col)
                    if raw in (None, ""):
                        continue
                    if name == "quality":
                        value = QUALITY[raw]
                    elif dtype == "int64":
                        value = int(raw)
                    else:
                        value = float(raw)
                        if not math.isfinite(value) or row.get("quality") == "missing" or row.get("valid") == "0":
                            continue
                    values[j], valid[j] = value, 1
                result[data_key] = values
                result["observation.valid_"+name] = valid
            yield result
