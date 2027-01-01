"""Local fixtures only. Exercise both export layouts and actual video encoding."""

import csv
import json
import math
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from xsquare_data.playback.grid import camera_grid, ticks
from xsquare_data.recording import export_episode as export
from xsquare_data.recording.align_export import align_csv
from xsquare_data.recording.topics import topics

T = 1_750_123_000_000_000_123


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


class ExportPipe(unittest.TestCase):
    def test_video_encoding_options(self):
        with patch.object(export, "ff") as ff, patch.object(export, "verify_video"):
            export.encode_video(iter(()), Path("camera.mp4"), 30, 6)
        args = ff.call_args.args
        for option, value in (("-c:v", "libx264"), ("-preset", "veryfast"),
                              ("-crf", "18"), ("-r", "30.00000000")):
            self.assertEqual(args[args.index(option)+1], value)

    def test_short_input_propagates(self):
        def broken():
            yield b"first"
            raise ValueError("truncated")
        with self.assertRaisesRegex(ValueError, "truncated"):
            with export.jpeg_input(broken()) as (name, reader):
                self.assertEqual(name, "pipe:0")
                self.assertEqual(reader.read(), b"first")

    def test_encoder_failure_does_not_block(self):
        with self.assertRaisesRegex(RuntimeError, "encoder stopped"):
            with export.jpeg_input((bytes(65536) for _ in range(100))) as _:
                raise RuntimeError("encoder stopped")


class Export(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_pose_gap_and_endpoints(self):
        path = self.root / "pose.csv"
        with path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "source_ns", "received_ns", "frame_id", *export.POSE])
            for t, z, qw in [(0, 0, 1), (66666666, 1, 0), (200000000, 0, -1)]:
                w.writerow([0, T + t, T + t + 1, "base", t, 0, 0, 0, 0, z, qw])
        dst = self.root / "aligned.csv"
        grid = ticks(T, T + 233333333)
        align_csv(path, dst, grid, False)
        rows = read(dst)
        self.assertEqual([int(r["source_ns"]) for r in rows], grid)
        self.assertEqual(float(rows[1]["x_m"]), 33333333)
        self.assertAlmostEqual(float(rows[1]["qz"]), math.sqrt(0.5))
        self.assertAlmostEqual(float(rows[1]["qw"]), math.sqrt(0.5))
        self.assertEqual(int(rows[1]["raw_source_end_ns"]), T + 66666666)
        self.assertEqual(rows[3]["quality"], "missing")
        self.assertEqual(rows[3]["x_m"], "")
        self.assertEqual(rows[-1]["raw_source_ns"], "")

    @unittest.skipUnless(shutil.which(str(export.FFMPEG)), "requires FFmpeg")
    def test_both_profiles(self):
        jpg = subprocess.check_output(
            [
                str(export.FFMPEG),
                "-loglevel",
                "error",
                "-f",
                "lavfi",
                "-i",
                "color=red:s=32x32",
                "-frames:v",
                "1",
                "-c:v",
                "mjpeg",
                "-f",
                "image2pipe",
                "-",
            ]
        )
        desktop = [
            ("front_camera", "/front", "CompressedImage"),
            *topics[1:3],
            *topics[6:8],
            *topics[14:16],
            *topics[9:11],
        ]
        for profile, schema in [("desktop", desktop), ("wheeled", topics)]:
            with self.subTest(profile=profile):
                dst = self.root / profile
                last_ms = 190 if profile == "desktop" else 201
                stats, samples = {}, []

                def decode(i, value, schema):
                    if i < 3:
                        return ["format"], ["cam", "jpeg"], jpg
                    return ["jaw_position", "jaw_velocity"], ["arm", value, ""], None

                for i, (name, _, kind) in enumerate(schema):
                    if i == 0:
                        times = [0, 34, 66, 100, 134, 166, last_ms]
                    elif i == 1:
                        times = [1, 201]
                    elif i == 2:
                        times = [2, 35, 68, 102, 135, 168, 190]
                    elif kind == "JointState":
                        times = list(range(-5, 191, 5))
                    else:
                        times = []
                    stamps = [T + ms * 1000000 for ms in times]
                    stats[name] = {
                        "count": len(times),
                        "first_ns": stamps[0] if times else 0,
                        "last_ns": stamps[-1] if times else 0,
                        "hz": 200,
                        "max_gap_ms": 5,
                    }
                    samples.extend(
                        (i, t, t + 123, 100 - abs(ms - 100))
                        for t, ms in zip(stamps, times)
                    )
                with patch.object(export, "decode", decode):
                    export.convert(
                        samples,
                        {
                            "profile": profile,
                            "topics": schema,
                            "stats": stats,
                            "warnings": [],
                            "seconds": 0.21,
                        },
                        dst,
                    )
                meta = json.loads((dst / "episode.json").read_text())
                self.assertFalse((dst / "raw").exists())
                retained = self.root / (profile + "-retained")
                with patch.object(export, "decode", decode):
                    export.convert(samples, dict(profile=profile, topics=schema, stats=stats,
                                   keep_raw_data=True, warnings=[], seconds=0.21), retained)
                info = json.loads((retained / "episode.json").read_text())
                raw = json.loads((retained / info["raw_manifest"]).read_text())
                for key, stream in raw["files"].items():
                    csv_rows = read(retained / "raw" / stream["csv"])
                    self.assertEqual(len(csv_rows), stats[key]["count"])
                    if "video" in stream:
                        self.assertEqual((retained / "raw" / stream["video"]).read_bytes(),
                                         jpg * len(csv_rows))
                        self.assertEqual(stream["jpeg_offsets_bytes"][-1], len(jpg)*len(csv_rows))
                self.assertEqual(info["alignment"], meta["alignment"])
                self.assertNotIn("raw", meta["alignment"])
                self.assertEqual(meta["time_origin_ns"], T)
                self.assertEqual(meta["seconds"], 5/30)
                self.assertEqual(meta["alignment"]["frames"], 6)
                self.assertEqual(meta["alignment"]["hz"], 30)
                for name, info in meta["files"].items():
                    rows = read(dst / info["csv"])
                    self.assertEqual(meta["stats"][name]["count"], 6)
                    self.assertEqual(
                        [int(row["source_ns"]) for row in rows],
                        ticks(T, T + 166666667),
                    )
                    self.assertEqual(
                        [int(row["frame"]) for row in rows], list(range(6))
                    )
                    if "video" in info:
                        self.assertTrue((dst / info["video"]).is_file())
                        self.assertEqual(info["playback_fps"], 30)
                        if shutil.which("ffprobe"):
                            rate = subprocess.check_output(
                                [
                                    "ffprobe",
                                    "-v",
                                    "error",
                                    "-show_entries",
                                    "stream=avg_frame_rate,width,height",
                                    "-of",
                                    "csv=p=0",
                                    str(dst / info["video"]),
                                ]
                            )
                            self.assertEqual(rate.strip(), b"32,32,30/1")
                    else:
                        self.assertEqual(float(rows[3]["jaw_position"]), 100)
                        self.assertAlmostEqual(
                            float(rows[1]["jaw_position"]), 33.333333
                        )
                        self.assertEqual(rows[1]["jaw_velocity"], "")
                        self.assertEqual(rows[-1]["quality"], "interpolated")
                        self.assertNotEqual(rows[-1]["jaw_position"], "")
                        self.assertEqual(meta["stats"][name]["missing"], 0)
                self.assertEqual(
                    camera_grid(dst.resolve(), meta), ticks(T, T + 166666667)
                )
                primary = read(dst / meta["files"][schema[0][0]]["csv"])
                self.assertEqual(
                    int(primary[-1]["raw_source_ns"]), T + 166000000
                )
                self.assertEqual(int(primary[-1]["source_ns"]), T + 166666667)
                self.assertEqual(primary[-1]["quality"], "nearest")
                right = read(dst / "videos/right_wrist.csv")
                self.assertEqual(right[-1]["quality"], "nearest")
                self.assertEqual(int(right[-1]["source_ns"]), T + 166666667)
                self.assertEqual(int(right[-1]["raw_source_ns"]), T + 168000000)
                self.assertEqual(int(right[-1]["raw_frame"]), 5)
                wrist = read(dst / "videos/left_wrist.csv")
                self.assertEqual(wrist[3]["quality"], "missing")
                self.assertEqual(wrist[3]["raw_frame"], "")
                self.assertEqual(int(wrist[0]["raw_source_ns"]), T + 1000000)
                self.assertFalse(list(dst.rglob("*.mjpg")))
                with self.assertRaises(FileExistsError):
                    export.convert([], {}, dst)
