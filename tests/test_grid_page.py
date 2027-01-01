"""Offline review fixtures. No robot, server or media decoder required."""

import csv
import json
import math
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from xsquare_data.playback import replay


class GridPage(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name).resolve()
        self.origin = 1_700_000_000_123_456_789
        self.meta = {
            "state": "saved",
            "task": "demo",
            "profile": "desktop",
            "time_origin_ns": self.origin,
            "seconds": 1,
            "files": {},
            "stats": {},
        }

    def stream(self, name, fields, rows, fps=None):
        path = self.folder / (name + ".csv")
        path.parent.mkdir(exist_ok=True)
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(fields)
            writer.writerows(rows)
        info = {"csv": name + ".csv"}
        if fps:
            path.with_suffix(".mp4").write_bytes(b"fixture")
            info.update(video=name + ".mp4", playback_fps=fps)
        self.meta["files"][name] = info
        self.meta["stats"][name] = {
            "count": len(rows),
            "hz": fps or 200,
            "max_gap_ms": 40,
        }

    def read(self):
        (self.folder / "episode.json").write_text(json.dumps(self.meta))
        before = {p: p.stat().st_mtime_ns for p in self.folder.rglob("*")}
        data = replay.data(self.folder)
        self.assertEqual(
            before, {p: p.stat().st_mtime_ns for p in self.folder.rglob("*")}
        )
        json.dumps(data, allow_nan=False)
        return data

    def test_legacy_video_and_feedback(self):
        t = self.origin + 10_000_000
        self.stream(
            "videos/front",
            ["frame", "time_s", "source_ns"],
            [[i, 0, t + ms * 1_000_000] for i, ms in enumerate([0, 20, 80, 99])],
            27,
        )
        self.stream(
            "videos/left_wrist", ["frame", "time_s"], [[0, 0.01], [1, 0.11]], 10
        )
        self.stream(
            "follower/left_arm",
            ["source_ns"] + [f"joint_{i}_position" for i in range(6, 0, -1)],
            [[t] + [0] * 6, [t + 100_000_000] + list(range(6, 0, -1))],
        )
        self.stream(
            "follower/left_gripper", ["time_s", "grip_position"], [[0.01, 0], [0.11, 3]]
        )
        d = self.read()
        self.assertFalse(d["aligned"])
        self.assertEqual(d["timeline"], [i / 30 for i in range(4)])
        self.assertEqual(d["seconds"], 0.1)
        self.assertEqual(d["cameras"][0]["frames"], [0, 1, 2, 3])
        self.assertEqual(d["cameras"][1]["frames"], [0, 0, 1, 1])
        arm, grip = d["signals"][1]
        self.assertAlmostEqual(arm[1][0][0], math.degrees(1 / 3), places=5)
        self.assertEqual([x[0][0] for x in grip], [0, 1, 2, 3])

    @patch("xsquare_data.playback.motion_replay.review", return_value="")
    def test_legacy_gaps_and_edges(self, _review):
        self.meta["profile"] = "wheeled"
        self.stream("videos/head", ["frame", "time_s"], [[0, 0], [1, 0.2]], 5)
        self.stream(
            "follower/right_gripper",
            ["time_s", "grip_position"],
            [[0.033333333, 1], [0.166666667, 2]],
        )
        d = self.read()
        self.assertEqual(d["cameras"][0]["frames"], [0, 0, None, None, None, 1, 1])
        self.assertEqual(
            [r[0] for r in d["signals"][3][1]], [None, [1], None, None, None, [2], None]
        )

    def test_aligned_preserves_holes(self):
        self.meta.update(alignment={"hz": 30, "frames": 4}, seconds=0.1)
        times = [[i, i / 30, self.origin + round(i * 1e9 / 30)] for i in range(4)]
        fields = ["frame", "time_s", "source_ns"]
        self.stream(
            "videos/front",
            fields + ["valid", "quality"],
            [
                row + list(flag)
                for row, flag in zip(
                    times, [(1, "exact"), (0, "exact"), (1, "missing"), (1, "nearest")]
                )
            ],
            30,
        )
        self.stream(
            "follower/left_gripper",
            fields + ["valid", "grip_position"],
            [
                times[3] + [1, 3],
                times[0] + [1, 0],
                times[2] + [1, ""],
                times[1] + [0, 1],
            ],
        )
        d = self.read()
        self.assertTrue(d["aligned"])
        self.assertEqual(d["timeline"], [i / 30 for i in range(4)])
        self.assertEqual(d["cameras"][0]["frames"], [0, None, None, 3])
        self.assertEqual([r[0] for r in d["signals"][1][1]], [[0], None, None, [3]])

    @unittest.skipUnless(shutil.which("node"), "requires Node.js")
    def test_page_seeks_and_plays_by_grid_index(self):
        page = Path(__file__).resolve().parents[1] / "web/replay.html"
        script = page.read_text().split("<script>")[1].split("</script>")[0]
        subprocess.run(["node", "--check"], input=script, text=True, check=True)
        harness = """
const assert=require('node:assert/strict')
const nodes={},$=id=>nodes[id]??={rows:[],replaceChildren(){}},fmt=String
let idx=0, running=true, runId=1, rate=1, raf, plotted
function plot(){plotted=idx}
function requestAnimationFrame(){}
const performance={now:()=>35}
const v={currentTime:0,readyState:2},mask={},label={}
const clips=[{v,mask,label,c:{frames:[0,0,1,null],fps:10}}]
const data={timeline:[0,1/30,2/30,.1],signals:[],aligned:false,hz:30}
render(2)
assert.equal(v.currentTime,.125)
assert.equal(plotted,2)
render(3)
assert.equal(mask.hidden,false)
tick(clips,1,0,0)
assert.equal(plotted,1)
assert.equal(v.currentTime,.025)
assert.equal(label.textContent,'#1 · 原帧 0')
data.aligned=true
clips[0].c={frames:[0,1,2,3],fps:30}
v.currentTime=.07
tick(clips,1,0,0)
assert.equal(plotted,2)
assert.equal(label.textContent,'#2')
assert.equal($('slider').value,2)
clips[0].c.frames[1]=null
render(1)
assert.equal(mask.hidden,false)
assert.equal(v.currentTime,1.25/30)
let now=0,seeks=0,pos=.95
performance.now=()=>now
const wrist={readyState:4,playbackRate:1,get currentTime(){return pos},
 set currentTime(t){seeks++;pos=t}}
const live=[clips[0],{v:wrist}]
data.timeline=Array.from({length:180},(_,i)=>i/30)
v.currentTime=1
for(now=0;now<500;now+=16)tick(live,1,0,0)
assert.equal(seeks,0)
assert.equal(wrist.playbackRate,1)
pos=.85;tick(live,1,0,0);assert.equal(wrist.playbackRate,1.06)
pos=1.15;tick(live,1,0,0);assert.equal(wrist.playbackRate,.94)
pos=.99;tick(live,1,0,0);assert.equal(wrist.playbackRate,1)
pos=.2;tick(live,1,0,0);now+=300;tick(live,1,0,0);assert.equal(seeks,0)
now+=101;tick(live,1,0,0);assert.equal(seeks,1)
pos=.2;tick(live,1,0,0);now+=1500;tick(live,1,0,0);assert.equal(seeks,1)
"""
        functions = (
            script[script.index("function render(") : script.index("let traces=")]
            + script[
                script.index("function tick(") : script.index("async function toggle(")
            ]
        )
        subprocess.run(["node"], input=functions + harness, text=True, check=True)
