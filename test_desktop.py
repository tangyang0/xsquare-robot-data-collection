"""Synthetic desktop inputs. No Docker, ROS, network devices or robot RPCs."""

import json, os, struct, subprocess, tempfile, time, unittest, sys, math, collections
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import desktop, desktop_reader, robot, replay, export_episode
from topics import canonical

CFG = {
    "profile": "desktop",
    "containers": {"tools": "fake-tools"},
    "camera_topics": {"front": "/front", "left": "/left", "right": "/right"},
}


def sample_cdr(kind, stamp, names=(), jpeg=b""):
    out = bytearray(b"\x00\x01\x00\x00" + struct.pack("<iI", *divmod(stamp, 10**9)))

    def align(n):
        out.extend(bytes(-(len(out) - 4) % n))

    def length(n):
        align(4)
        out.extend(struct.pack("<I", n))

    def string(s):
        data = s.encode() + b"\0"
        length(len(data))
        out.extend(data)

    string("fixture")
    if kind == "CompressedImage":
        string("jpeg")
        length(len(jpeg))
        out.extend(jpeg)
    elif kind == "JointState":
        length(len(names))
        for name in names:
            string(name)
        for v in (0.1, 0.0, 0.01):
            length(len(names))
            align(8)
            out.extend(struct.pack("<%dd" % len(names), *([v] * len(names))))
    else:
        align(8)
        out.extend(struct.pack("<7d", 0, 0, 0, 0, 0, 0, 1))
    return bytes(out)


class DesktopTests(unittest.TestCase):
    def test_mapping(self):
        spec = desktop.profile(CFG)
        self.assertEqual(len(spec["streams"]), 7)
        self.assertTrue(all(t[1] == "/joint_states" for t in spec["streams"][3:]))
        self.assertEqual(spec["names"]["right_arm"][5], "right_arm_joint6")
        with self.assertRaises(ValueError):
            desktop.profile(dict(CFG, profile="wheeled"))
        with self.assertRaises(ValueError):
            desktop.profile(
                dict(CFG, camera_topics=dict.fromkeys(CFG["camera_topics"], "/same"))
            )

    def test_split(self):
        msg = SimpleNamespace(
            name=["b", "a", "c"], position=[1, 2, 3], velocity=[], effort=[4, 5, 6]
        )
        self.assertEqual(
            desktop_reader.split_joint(msg, ["a", "b"]), [[2, 1], [], [5, 4]]
        )
        with self.assertRaises(KeyError):
            desktop_reader.split_joint(msg, ["missing"])
        msg.position[0] = math.nan
        with self.assertRaises(ValueError):
            desktop_reader.split_joint(msg, ["b"])

    def test_extra(self):
        spec = desktop.profile(
            dict(
                CFG,
                master_joint_topic="/master",
                pose_topics={"left": "/pose_l", "right": "/pose_r"},
            )
        )
        self.assertEqual(len(spec["streams"]), 13)
        canonical(dict(profile="desktop", topics=spec["streams"]))
        for i, (k, p, kind) in enumerate(spec["streams"][3:], 3):
            raw = sample_cdr(kind, 1234, spec["names"].get(k, []))
            cols, values, _ = export_episode.decode(i, raw, spec["streams"])
            self.assertEqual(len(cols) + 1, len(values))

    def test_no_motion(self):
        with (
            patch.object(robot, "profile", "desktop"),
            patch.object(robot, "vendor_home") as home,
        ):
            for action in (
                "record",
                "prepare",
                "physical_check",
                "physical_start",
                "take_lock",
                "take_capture",
            ):
                with self.assertRaises(ValueError):
                    robot.request({"cmd": action})
            home.assert_not_called()

    @unittest.skipUnless(os.access(robot.FFMPEG, os.X_OK), "FFmpeg needed")
    def test_media(self):
        with tempfile.TemporaryDirectory() as d:
            subprocess.run(
                [sys.executable, __file__, "--fixture", d], check=True, timeout=45
            )
            folder = next(Path(d).glob("*/episode_*"))
            subprocess.run(
                [sys.executable, "inspect_episode.py", str(folder), "--video"],
                check=True,
                timeout=15,
                stdout=subprocess.PIPE,
            )
            m = replay.data(folder)
            self.assertEqual(len(m["streams"]), 7)
            self.assertFalse(m["leader"])
            self.assertFalse(m["warnings"])
            self.assertEqual(m["cameras"][0]["name"], "front")
            self.assertAlmostEqual(m["signals"][1][0][0][0][0], math.degrees(0.1), 5)
            self.assertFalse((folder / "robot").exists())
            self.assertEqual(len(list(folder.glob("videos/*.mp4"))), 3)
            self.assertEqual(len(list(folder.rglob("*.csv"))), 7)


def fixture(output):
    desktop.configure(CFG, output)
    robot.running = True
    spec = desktop.profile(CFG)
    jpeg = subprocess.check_output(
        [
            str(robot.FFMPEG),
            "-v",
            "error",
            "-f",
            "lavfi",
            "-i",
            "testsrc2=size=192x108:rate=30",
            "-frames:v",
            "1",
            "-threads",
            "1",
            "-f",
            "mjpeg",
            "-",
        ]
    )
    now = time.monotonic()
    robot.recent = [
        collections.deque(now - 1 + j / 30 for j in range(31)) for _ in robot.topics
    ]
    packet = robot.request(dict(cmd="desktop_record", task="Offline test"))
    assert packet["active"]
    for j in range(30):
        for i, (key, _, kind) in enumerate(robot.topics):
            ts = 1700000000000000000 + round(j * 1e9 / 30)
            b = sample_cdr(kind, ts, spec["names"].get(key, ()), jpeg)
            robot.db.write(export_episode.HEADER.pack(i, ts, ts, len(b)) + b)
            if not j:
                robot.first[i] = ts
            robot.counts[i] += 1
            robot.prev[i] = ts
    robot.start = time.monotonic() - 1
    robot.request(dict(cmd="save", episode=packet["episode"]))
    robot.worker.shutdown(wait=True)
    assert not robot.failures, robot.failures
    saved = robot.final / "episode.json"
    export_episode.atomic_json(
        saved, dict(json.loads(saved.read_text()), synthetic=True)
    )
    robot.restore()
    assert robot.result["state"] == "saved"
    assert (
        json.loads((robot.final / "episode.json").read_text())["profile"] == "desktop"
    )


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--fixture":
        fixture(Path(sys.argv[2]))
    else:
        unittest.main()
