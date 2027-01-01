import unittest, threading, tempfile, time, sys
from pathlib import Path
from unittest.mock import patch
from xsquare_data.playback import replay
from xsquare_data.playback import motion_replay as motion
from xsquare_data.wheeled.quanta_motion_adapter import submit


class FakeConsole:
    def __init__(self):
        self.hardware = {
            "arms": {
                s: dict(
                    lower=[-1] * 6,
                    upper=[1] * 6,
                    gripper_closed_rad=0.0,
                    gripper_open_rad=1.0,
                )
                for s in motion.SIDES
            }
        }
        self.owner = "mock"
        self.last_lease = time.monotonic()
        self.estopped = self.fault = self.recovery_only = False
        self.drive = {"active": False}
        self.log = []
        self.cancelled = False
        self.pos = {s.title(): [0.0] * 6 for s in motion.SIDES}
        self.grip = {"Left": 0.0, "Right": 0.0}
        self.fault_after = None

    def require_arm_ready(self, mode, sides):
        self.require_mode(mode)

    def require_motion_controller(self, names, label):
        pass

    def require_mode(self, mode):
        if mode != 1:
            raise AssertionError()

    def joints(self, side):
        return self.pos[side.title()]

    def rpc(self, name, body, timeout):
        side = "Left" if name.startswith("Left") else "Right"
        if name.endswith("GetPosition"):
            return {"position": self.grip[side]}
        self.log.append(name)
        if self.fault_after == len(self.log):
            self.owner = None
        if name.endswith("SetJointPositions"):
            self.pos[side] = body["positions"]
        elif name.endswith("SetPosition"):
            self.grip[side] = body["position"]
        else:
            raise AssertionError(name)

    def cancel(self, emergency):
        self.cancelled = emergency

    def start_job(self, name, worker):
        self.job = {"stop": threading.Event()}
        worker(self.job)


class Replay(unittest.TestCase):
    def setUp(self):
        self.c = FakeConsole()
        self.plan = motion.Plan(tuple((i * 0.001,) * 14 for i in range(4)), {}, ())

    def execute(self, permit=lambda: True):
        return submit(self.c, "mock", self.plan, permit)

    def test_all_targets(self):
        self.execute()
        self.assertEqual(len(self.c.log), 16)
        self.assertEqual(self.c.pos["Left"], [0.003] * 6)
        self.assertEqual(self.c.grip["Right"], 0.003)
        self.assertFalse(self.c.cancelled)

    def test_lost_lease(self):
        self.c.fault_after = 2
        with self.assertRaises(ValueError):
            self.execute()
        self.assertEqual(len(self.c.log), 2)
        self.assertTrue(self.c.cancelled)

    def test_permission(self):
        with self.assertRaises(ValueError):
            self.execute(lambda: False)
        self.assertEqual(self.c.log, [])

    def test_start_pose(self):
        self.c.pos["Left"][2] = 0.08
        with self.assertRaises(ValueError):
            self.execute()
        self.assertEqual(self.c.log, [])

    def test_tracking(self):
        def read(s):
            return [0.0 if not self.c.log else 0.5] * 6

        self.c.joints = read
        with self.assertRaises(ValueError):
            self.execute()
        self.assertTrue(self.c.cancelled)

    def test_deadline(self):
        with patch.object(motion.time, "monotonic", side_effect=[0.0, 0.0, 1.0]):
            with self.assertRaises(ValueError):
                motion.run(
                    self.plan,
                    motion.Mirror(self.c.hardware, self.plan.points[0]),
                    clock=motion.time.monotonic,
                    sleep=lambda x: None,
                )

    def test_limits(self):
        for x in (float("nan"), 2, 0.25):
            with self.assertRaises(ValueError):
                motion.validate([(0.0,) * 14, (x,) * 14], self.c.hardware)

    def test_block(self):
        self.plan = motion.Plan(self.plan.points, {}, ("warning",))
        with self.assertRaises(ValueError):
            self.execute()
        self.assertFalse(self.c.log)

    def test_gaps(self):
        self.assertIsNone(replay.nearest([(1, [1])], 1.4)[0])
        self.assertEqual(replay.nearest([(1, [1]), (1.05, [2])], 1.04)[0], [2])

    def test_ranges(self):
        self.assertEqual(replay.byte_range("bytes=5-9", 10), (5, 9))
        self.assertEqual(replay.byte_range("bytes=-3", 10), (7, 9))
        with self.assertRaises(ValueError):
            replay.byte_range("bytes=10-", 10)

    def test_paths(self):
        for path in [
            "/review/../secret",
            "/review/20261231_200110_8c89/episode_000001/../../secret",
            "/api",
            "/review/list?cmd=cycle",
        ]:
            self.assertIsNone(replay.ROUTE.fullmatch(path))
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "head.mp4"
            f.symlink_to(Path(sys.executable))
            with self.assertRaises(FileNotFoundError):
                replay.file_at(Path(d), "head.mp4")
