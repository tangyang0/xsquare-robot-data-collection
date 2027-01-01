import csv
import tempfile
import unittest
from pathlib import Path

from xsquare_data.playback.grid import ticks
from xsquare_data.recording.trim import trim_aligned, motion_window


class TrimTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.grid = ticks(123456789, 4123456789)
        self.files, self.stats, self.topics = {}, {}, []

    def add(self, key, values, kind="JointState"):
        self.files[key] = {"csv": key + ".csv"}
        self.stats[key] = {}
        self.topics.append((key, "", kind))
        with (self.root / (key + ".csv")).open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["frame","time_s","source_ns","raw_source_ns","raw_source_end_ns",
                        "received_ns","received_end_ns","quality","joint_position"])
            for i, t in enumerate(self.grid):
                w.writerow([i,i/30,t,t-1,t+1,t+2,t+3,"exact",values(i)])

    def test_shared_clock_preserves_pause_and_raw_stamps(self):
        self.add("master_left_arm", lambda i: .1 if i >= 31 else 0)
        self.add("right_gripper", lambda i: .2 if i >= 90 else 0)
        self.add("front_camera", lambda i: i, "CompressedImage")
        grid, trim = trim_aligned(self.root,self.topics,self.files,self.stats,self.grid)
        self.assertEqual((trim["removed_head"], trim["removed_tail"]), (22,15))
        self.assertEqual(grid, ticks(self.grid[22], self.grid[105]))
        for key, info in self.files.items():
            with (self.root / info["csv"]).open(encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([int(r["source_ns"]) for r in rows], grid)
            self.assertEqual(int(rows[0]["raw_source_ns"]), self.grid[22]-1)
            self.assertEqual(int(rows[-1]["raw_source_end_ns"]), self.grid[105]+1)
            self.assertEqual(self.stats[key]["count"], 84)
            self.assertEqual(rows[0]["frame"], "0")

    def test_static_and_missing_data_intact(self):
        self.add("left_arm", lambda i: .0003*(i%2))
        self.assertEqual(motion_window(self.root,self.topics,self.files,121),(0,121))
        self.add("right_arm", lambda i: "" if i == 45 else int(i >= 90))
        self.assertEqual(motion_window(self.root,self.topics,self.files,121),(0,121))

    def test_missing_edges_and_internal_gap(self):
        for key, kind, missing in (("arm", "JointState", {0, 1, 60, 120}),
                                   ("pose", "PoseStamped", {119, 120}),
                                   ("cam", "CompressedImage", {2})):
            self.add(key, lambda i: 0, kind)
            p = self.root / self.files[key]["csv"]
            with p.open() as f:
                rows = list(csv.reader(f))
            for i in missing:
                rows[i+1][7] = "missing"
            with p.open("w", newline="") as f:
                csv.writer(f).writerows(rows)
        grid, trim = trim_aligned(self.root,self.topics,self.files,self.stats,self.grid)
        self.assertEqual((trim["missing_head"], trim["missing_tail"]), (3,2))
        self.assertEqual(grid, ticks(self.grid[3], self.grid[118]))
        self.assertEqual(self.stats["arm"]["missing"], 1)
        self.assertEqual(self.stats["pose"]["missing"], 0)

    def test_motion_at_end_is_not_padded(self):
        self.add("right_arm",lambda i: max(0,i-60)*.01)
        self.assertEqual(motion_window(self.root,self.topics,self.files,121),(52,121))

    def test_export_selects_same_frames_for_three_cameras(self):
        from xsquare_data.recording.align_export import align
        from unittest.mock import Mock
        raw = self.root / "raw"
        raw.mkdir()
        meta = dict(topics=[], files={}, stats={}, warnings=[], seconds=4, units={})
        cams = ["front_camera", "left_wrist_camera", "right_wrist_camera"]
        for name in cams + ["right_gripper"]:
            camera = name in cams
            meta["topics"].append((name, "", "CompressedImage" if camera else "JointState"))
            meta["stats"][name] = dict(count=121, first_ns=self.grid[0], last_ns=self.grid[-1])
            info = meta["files"][name] = {"csv": name+".csv"}
            if camera:
                info["video"] = name+".mp4"
                (raw / (name+".mjpg")).write_bytes(bytes(range(121)))
            with (raw / info["csv"]).open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow((["frame"] if camera else []) +
                           ["time_s","source_ns","received_ns","frame_id","joint_position"])
                for i, t in enumerate(self.grid):
                    w.writerow(([i] if camera else []) + [i/30,t,t,"id",int(30<=i<90)])
        frames = []
        def encode(stream, dst, hz, n):
            frames.append((b"".join(stream),hz,n))
        m = align(meta, {c:list(range(122)) for c in cams}, self.root, self.root, encode, Mock())
        self.assertEqual(frames, [(bytes(range(21,106)),30,85)]*3)
        self.assertEqual(m["time_origin_ns"], self.grid[21])
        self.assertEqual(m["seconds"],84/30)
