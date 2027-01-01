"""Write a local LeRobot v3 dataset. Never issue commands or upload data."""

import csv
import json
import os
import shutil
import tempfile
from contextlib import closing
from pathlib import Path

from xsquare_data.playback.replay import file_at
from .dataset import STREAMS, positions
from .episode_pool import ordered_results
from .export_fields import QUALITY, archive, extra_frames, schema


class VideoStatistics:
    """LeRobot 0.4.4 streaming hook. No codec, temporary images or video writes."""

    def __init__(self, stats):
        self.stats = stats

    def start_episode(self, video_keys, temp_dir):
        pass

    def feed_frame(self, key, image):
        # Real frames have already been decoded and measured in the worker.
        pass

    def finish_episode(self):
        return {key: (None, stats) for key, stats in self.stats.items()}

    def cancel_episode(self):
        self.stats = {}

    close = cancel_episode


def video_dataset():
    from lerobot.datasets.lerobot_dataset import LeRobotDataset, write_info

    class OriginalVideoDataset(LeRobotDataset):
        def _save_episode_data(self, episode_buffer):
            # HF encodes one-element vectors as scalar columns. Keep the
            # original buffer shaped for LeRobot statistics and validation.
            data = episode_buffer.copy()
            for key in self.hf_features:
                if getattr(data[key], "shape", ())[1:] == (1,):
                    data[key] = data[key][:, 0]
            return super()._save_episode_data(data)

        def _save_episode_video(self, video_key, episode_index, temp_path=None):
            # One source per episode. Never pass originals to LeRobot's temporary
            # video handler: it moves files, concatenates and deletes directories.
            chunk, index = divmod(episode_index, self.meta.chunks_size)
            dest = self.root / self.meta.video_path.format(
                video_key=video_key, chunk_index=chunk, file_index=index)
            dest.parent.mkdir(exist_ok=True, parents=True)
            src = self.archived_videos[video_key]
            try:
                os.link(src, dest)  # internal to this export, never linked to capture data
            except OSError:
                if dest.exists():
                    raise
                shutil.copyfile(src, dest)
            if episode_index == 0:
                self.meta.update_video_info(video_key)
                write_info(self.meta.info, self.meta.root)
            prefix = "videos/" + video_key
            return {"episode_index": episode_index, prefix+"/chunk_index": chunk,
                    prefix+"/file_index": index, prefix+"/from_timestamp": 0.0,
                    prefix+"/to_timestamp": self.video_frames / self.fps}

    return OriginalVideoDataset


def cameras(profile):
    return ("front_camera" if profile == "desktop" else "head_camera",
            "left_wrist_camera", "right_wrist_camera")


def image_rows(folder, meta, key, movie):
    stream = movie.streams.video[0]
    if stream.codec_context.name != "h264" or stream.average_rate != 30:
        raise ValueError(f"{key} 需要原始 30 FPS H.264 视频")
    with file_at(folder, meta["files"][key]["csv"]).open(encoding="utf-8-sig") as f:
        for i, (row, image) in enumerate(zip(csv.DictReader(f), movie.decode(video=0), strict=True)):
            if (int(row["frame"]) != i or row["quality"] == "missing"
                    or int(row["source_ns"]) != meta["time_origin_ns"] + (i*10**9+15)//30):
                raise ValueError(f"{key} 第 {i} 帧无效")
            if image.pts is None or abs(image.pts * image.time_base - i / 30) > float(stream.time_base):
                raise ValueError(f"{key} 第 {i} 帧视频时间轴不符")
            yield image.to_ndarray(format="rgb24")


def vectors(folder, meta):
    layout = None
    for index, group in enumerate(zip(*(positions(folder, meta, k) for k in STREAMS), strict=True)):
        columns = tuple(col for names, _ in group for col in names)
        if layout is None:
            layout = columns
        if columns != layout or any(values is None for _, values in group):
            raise ValueError(f"第 {index} 帧关节或夹爪缺失")
        values = tuple(value for _, data in group for value in data)
        yield columns, values


def prepare_episode(job):
    import av
    from lerobot.datasets.compute_stats import RunningQuantileStats, auto_downsample_height_width

    (name, source, meta), folder, views = job
    # Only publish complete snapshots. Reuse them when retrying a broken pool.
    if not folder.exists():
        folder.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=folder.parent) as tmp:
            snapshot = Path(tmp) / "snapshot"
            archive(source, meta, snapshot)
            snapshot.rename(folder)
    shapes, stats = {}, {}
    for view in views:
        key = "observation.images." + view
        tracker = RunningQuantileStats()
        count = 0
        with av.open(str(file_at(folder, meta["files"][view]["video"]))) as movie:
            movie.streams.video[0].thread_count = 1
            for image in image_rows(folder, meta, view, movie):
                if shapes.setdefault(key, image.shape) != image.shape:
                    raise ValueError(f"{name} 相机尺寸不一致")
                chw = auto_downsample_height_width(image.transpose(2, 0, 1))
                tracker.update(chw.transpose(1, 2, 0).reshape(-1, 3))
                count += 1
        if count != meta["alignment"]["frames"]:
            raise ValueError(f"{name} 帧数不一致")
        stats[key] = tracker.get_statistics()
    return shapes, stats


def export(items, output, profile):
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    tasks = list(dict.fromkeys(m["task"] for _, _, m in items))
    if not tasks or any(not isinstance(t, str) or not t.strip() for t in tasks):
        raise ValueError("缺少任务名称")
    views = cameras(profile)
    errors = []
    for name, folder, meta in items:
        aligned = meta.get("alignment") or {}
        if (meta.get("profile","wheeled") != profile
                or aligned.get("hz") != 30 or not aligned.get("frames")):
            errors.append(f"{name} 机型或时间轴不匹配")
        for k in STREAMS + views:
            if k not in meta["files"] or meta["stats"][k].get("missing"):
                errors.append(f"{name} 缺失 {k}")
    if errors:
        raise ValueError("\n".join(errors))

    import numpy as np
    Dataset = video_dataset()

    groups, extra_features = schema(items)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        root = Path(tmp) / "dataset"
        ds = None
        sources = []
        jobs = [(item, Path(tmp) / "xsquare_originals" / f"episode_{i:06d}", views)
                for i, item in enumerate(items)]
        try:
            with closing(ordered_results(prepare_episode, jobs)) as prepared:
                for index, (shapes, stats) in enumerate(prepared):
                    (name, _, meta), folder, _ = jobs[index]
                    original = str(folder.relative_to(tmp))
                    # LeRobot validates shape on add_frame but streaming video
                    # columns never enter parquet. MP4 bytes come from the snapshot.
                    pixels = {k: np.broadcast_to(np.uint8(0), shape) for k, shape in shapes.items()}
                    count = 0
                    extras = extra_frames(folder, meta, groups, extra_features)
                    for (columns, values), extra in zip(vectors(folder, meta), extras, strict=True):
                        if ds is None:
                            layout = columns
                            features = {
                                **extra_features,
                                "observation.state": dict(dtype="float32", shape=(14,), names=list(columns[:14])),
                                "action": dict(dtype="float32", shape=(14,), names=list(columns[14:])),
                                **{k:dict(dtype="video", shape=im.shape, names=["height","width","channels"])
                                   for k,im in pixels.items()},
                            }
                            ds = Dataset.create(repo_id="local/xsquare_"+profile, root=root,
                                robot_type="xsquare_"+profile, fps=30, features=features,
                                video_backend="pyav", streaming_encoding=False)
                        if count == 0:
                            ds._streaming_encoder = VideoStatistics(stats)
                        if columns != layout or any(im.shape != features[k]["shape"] for k,im in pixels.items()):
                            raise ValueError(f"{name} 关节顺序或相机尺寸不一致")
                        ds.add_frame({"task":meta["task"], "observation.state":np.asarray(values[:14], np.float32),
                                      "action":np.asarray(values[14:], np.float32), **extra, **pixels})
                        count += 1
                    if count != meta["alignment"]["frames"]:
                        raise ValueError(f"{name} 帧数不一致")
                    ds.video_frames = count
                    ds.archived_videos = {"observation.images."+k: file_at(folder, meta["files"][k]["video"])
                                          for k in views}
                    ds.save_episode()
                    sources.append(dict(original=original, episode_index=index, source=name, task=meta["task"], frames=count,
                                        time_origin_ns=meta["time_origin_ns"], warnings=meta.get("warnings", [])))
        finally:
            if ds is not None:
                ds.finalize()
        (Path(tmp) / "xsquare_originals").rename(root / "xsquare_originals")
        info = json.loads((root/"meta/info.json").read_text())
        if (info["total_episodes"] != len(items) or info["total_tasks"] != len(tasks)
                or info["total_frames"] != sum(s["frames"] for s in sources)):
            raise ValueError("导出数量不一致")
        (root/"meta/xsquare_sources.json").write_text(json.dumps(
            dict(task=tasks[0] if len(tasks)==1 else None, tasks=tasks, profile=profile, action_source="master_joint_feedback",
                 quality_codes=QUALITY, episodes=sources), ensure_ascii=False, indent=2), encoding="utf8")
        if output.exists() or output.is_symlink():
            raise FileExistsError(output)
        root.rename(output)
