"""Synthetic desktop inputs. No Docker, ROS, network devices or robot RPCs."""

import json, os, struct, subprocess, tempfile, time, unittest, sys, math, collections
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from xsquare_data.desktop import app as desktop
from xsquare_data.ros import desktop_reader
from xsquare_data.recording import recorder as robot
from xsquare_data.playback import replay
from xsquare_data.recording import export_episode
from xsquare_data.recording.topics import canonical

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
    def test_separate_master_grippers(self):
        keys = ["master_left_gripper", "master_right_gripper"]
        overrides = {k: "/" + k + "/joint_states" for k in keys}
        cfg = dict(CFG, master_joint_topic="/joint_states", joint_topics=overrides,
                   joint_names={k: [k] for k in keys})
        spec = desktop.profile(cfg)
        paths = {k: path for k, path, _ in spec["streams"]}
        for k in keys:
            self.assertEqual(paths[k], overrides[k])
            self.assertEqual(spec["names"][k], [k])
        self.assertEqual(paths["master_left_arm"], "/joint_states")
        self.assertEqual(paths["left_gripper"], "/joint_states")
        overrides[keys[0]] = "bad path"
        with self.assertRaises(ValueError):
            desktop.profile(cfg)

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
        idx = desktop_reader.joint_index(msg)
        self.assertEqual(desktop_reader.split_joint(msg, ["c"], idx), [[3], [], [6]])
        with self.assertRaises(ValueError):
            desktop_reader.joint_index(SimpleNamespace(name=["a", "a"], position=[1, 2]))
        msg.position[0] = math.nan
        with self.assertRaises(ValueError):
            desktop_reader.split_joint(msg, ["b"])

    def test_leader_gripper_position_only(self):
        from xsquare_data.tools.export_fields import group
        msg = SimpleNamespace(name=["jaw"], position=[.25], velocity=[.1], effort=[.5])
        header = SimpleNamespace(stamp=SimpleNamespace(sec=53, nanosec=777), frame_id="base_link")
        for key in ("master_left_gripper","master_right_gripper","left_gripper","right_gripper",
                    "master_left_arm","master_right_arm","left_arm","right_arm"):
            schema = [(key,"/test","JointState")]
            fields = desktop_reader.split_joint(msg, msg.name, key=key)
            raw = desktop_reader.joint_packet(header, msg.name, fields)
            cols, values, _ = export_episode.decode(0, raw, schema)
            self.assertEqual(struct.unpack_from("<iI",raw,4),(53,777))
            leader = key.startswith("master_") and key.endswith("_gripper")
            self.assertEqual(values,["base_link",.25] if leader else ["base_link",.25,.1,.5])
            self.assertEqual(len(cols),1 if leader else 3)
            self.assertEqual(group(key,"jaw_position"),"position")
            for field in ("velocity","effort"):
                self.assertEqual(group(key,"jaw_"+field),None if leader else field)
            old = desktop_reader.joint_packet(header,msg.name,[[.25],[0.],[0.]])
            self.assertEqual(len(export_episode.decode(0,old,schema)[0]),3)

    def test_joint_packet_fields_and_alignment(self):
        stamp = SimpleNamespace(sec=42, nanosec=987)
        for frame in ("", "base_link", "中文", "fixture"):
            header = SimpleNamespace(stamp=stamp, frame_id=frame)
            for n in (1, 6):
                names = ["arm_joint" + str(i) for i in range(n)]
                for vel, eff in ((True, True), (False, True), (True, False), (False, False)):
                    arrays = [[0.1]*n, [0.0]*n if vel else [], [0.01]*n if eff else []]
                    raw = desktop_reader.joint_packet(header, names, arrays)
                    cols, values, _ = export_episode.decode(0, bytes(raw), [("arm", "", "JointState")])
                    self.assertEqual(struct.unpack_from("<iI", raw, 4), (42, 987))
                    self.assertEqual(values, [frame] + sum((a or [""] * n for a in arrays), []))
                    self.assertEqual(len(cols), 3*n)
                    if frame == "fixture" and vel and eff:
                        self.assertEqual(raw, sample_cdr("JointState", 42000000987, names))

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
                [sys.executable, "-m", "tests.test_desktop", "--fixture", d], check=True, timeout=45
            )
            folder = next(Path(d).resolve().glob("*/*/episode_*"))
            subprocess.run(
                [sys.executable, "-m", "xsquare_data.tools.inspect_episode", str(folder), "--video"],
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
            self.assertEqual(len(list(folder.glob("*/*.csv"))), 7)
            self.assertFalse((folder / "raw").exists())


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
    # Small synthetic fixture, deterministic disk budget for the recording test.
    with patch.object(robot, "free", return_value=15.0):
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
