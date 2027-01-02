"""Offline wheel replay with a virtual clock and a fake four-channel controller."""

import unittest
from dataclasses import replace
from unittest.mock import patch

from tests.test_replay import FakeConsole
from tests.test_session import WorkerConsole
from xsquare_data.playback.grid import ticks
from xsquare_data.playback.motion_replay import Plan
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.wheeled.grid import validate_grid
from xsquare_data.wheeled.quanta_motion_adapter import submit
from xsquare_data.wheeled.replay_worker import execute, verify_expected


def trajectory(values):
    stamps = ticks(0, round((len(values) - 1) * 1e9 / 30))
    return Plan(tuple((x,) * 14 for x in values), {}, (), tuple(stamps))


class GridTests(unittest.TestCase):
    def setUp(self):
        self.c = FakeConsole()
        self.plan = trajectory([0, 0.001, 0.002, 0.003])
        self.now = 0
        self.sent = []
        self.delay = 0

    def sleep(self, seconds):
        self.now += round(seconds * 1e9)

    def play(self, permit=lambda: True):
        original = self.c.rpc

        def rpc(name, body, timeout):
            if "Set" in name:
                self.sent.append((self.now, name, body))
                self.now += self.delay
            else:
                self.now += (len(self.sent) % 7) * 100_000
            return original(name, body, timeout)

        with (
            patch.object(self.c, "rpc", rpc),
            patch("time.monotonic_ns", lambda: self.now),
            patch("time.sleep", self.sleep),
        ):
            submit(self.c, self.c.owner, self.plan, permit)

    def test_absolute_grid_and_gripper_events(self):
        values = [0, 0.001, 0.002, 0.002, 0.001, 0] * 50
        self.plan = trajectory(values)
        self.delay = 800_000
        self.play()
        self.assertEqual(len(self.sent), 4 * len(values))
        first = self.sent[0][0]
        for i, offset in enumerate(self.plan.offsets_ns):
            frame = self.sent[4 * i : 4 * i + 4]
            self.assertEqual(frame[0][0] - first, offset)
            for j, (_, name, body) in enumerate(frame):
                self.assertTrue(name.startswith("Left" if j < 2 else "Right"))
                self.assertEqual(
                    body,
                    {"position": values[i]}
                    if j % 2
                    else {"positions": [values[i]] * 6},
                )

    def test_preflight_and_timing(self):
        v, a = validate_grid(self.plan, self.c.hardware)
        self.assertAlmostEqual(v, 0.03)
        self.assertAlmostEqual(a, 0.9)
        for stamps in [
            (0,),
            (1, 33333333, 66666667, 100000000),
            (0, 5000000, 10000000, 15000000),
            (0, 0, 0, 0),
        ]:
            with self.assertRaises(ValueError):
                validate_grid(replace(self.plan, offsets_ns=stamps), self.c.hardware)

    def test_reject_before_claim(self):
        for plan in (
            trajectory([0, LIMITS.trajectory.adjacent_target_rad + .001]),
            trajectory([0, 1.1]),
            trajectory([float("nan"), 0]),
            trajectory([-0.1, -0.1]),
            replace(self.plan, blocked=("stop",)),
        ):
            c = WorkerConsole()
            with self.assertRaises(ValueError):
                execute(c, plan, lambda: True)
            self.assertFalse(c.claimed or c.log)

    def test_worker_protocol(self):
        points = list(map(list, self.plan.points))
        data = {"points": points, "offsets_ns": list(self.plan.offsets_ns)}
        legacy = replace(self.plan, offsets_ns=())
        verify_expected(self.plan, data)
        verify_expected(legacy, points)
        for plan, payload in [
            (legacy, data),
            (self.plan, points),
            (self.plan, dict(data, offsets_ns=[0])),
            (self.plan, dict(data, points=points[::-1])),
        ]:
            with self.assertRaises(ValueError):
                verify_expected(plan, payload)

    def test_lost_lease(self):
        self.c.fault_after = 2
        with self.assertRaises(ValueError):
            self.play()
        self.assertEqual(len(self.sent), 2)
        self.assertTrue(self.c.cancelled)

    def test_late_wakeup_never_catches_up(self):
        def late_sleep(seconds):
            self.now += round(seconds * 1e9)
            if self.sent:
                self.now += 50_000_000

        self.sleep = late_sleep
        with self.assertRaisesRegex(ValueError, "超时"):
            self.play()
        self.assertEqual(len(self.sent), 4)
        self.assertTrue(self.c.cancelled)

    def test_deadline_during_frame(self):
        self.delay = 18_000_000
        with self.assertRaisesRegex(ValueError, "超时"):
            self.play()
        self.assertEqual(len(self.sent), 2)
        self.assertTrue(self.c.cancelled)

    def test_stop_between_channels(self):
        with self.assertRaises(ValueError):
            self.play(lambda: len(self.sent) < 1)
        self.assertEqual(len(self.sent), 1)
        self.assertTrue(self.c.cancelled)

    def test_feedback_guards(self):
        t = LIMITS.tracking
        for count, threshold in [(0, t.initial_rad), (4, t.moving_rad), (16, t.final_rad)]:
            error = threshold + .001
            self.setUp()
            original = self.c.joints

            def joints(side, original=original, count=count, error=error):
                q = original(side)
                return [x - error for x in q] if len(self.sent) == count else q

            self.c.joints = joints
            with self.assertRaises(ValueError):
                self.play()
            self.assertEqual(len(self.sent), count)
            self.assertEqual(self.c.cancelled, bool(count))


class SharedSourceTests(unittest.TestCase):
    def test_same_adjacent_limit_for_every_axis(self):
        hw = FakeConsole().hardware
        limit = LIMITS.trajectory.adjacent_target_rad
        for axis in range(14):
            for extra in (0., .001):
                point = [0.] * 14
                point[axis] = limit + extra
                plan = Plan(((0.,)*14, tuple(point)), {"hz":30}, (), (0,33333333))
                if extra:
                    with self.assertRaisesRegex(ValueError, "相邻目标变化"):
                        validate_grid(plan, hw)
                else:
                    validate_grid(plan, hw)

    def test_native_home_then_pose_and_grippers(self):
        from types import SimpleNamespace
        c = WorkerConsole()
        c.sdk = SimpleNamespace(methods={side+"ArmController/SetEndPose": True
                                         for side in ("Left","Right")})
        events = []
        c.home_dual_arms = lambda: c.start_job("home", lambda _: events.append("home"))
        c.mode = 1

        def switch(mode, check):
            check()
            events.append(mode)
            c.mode = mode

        c.set_manipulator_mode = switch
        c.require_mode = lambda mode: self.assertEqual(mode, c.mode)
        rpc = c.rpc

        def record(name, body, timeout):
            if name.endswith("SetEndPose"):
                events.append((name, body["position"]["x"], body["orientation"]["w"]))
            else:
                return rpc(name, body, timeout)

        c.rpc = record
        pair = ((.01,0,0,0,0,0,1), (.02,0,0,0,0,0,1))
        plan = replace(trajectory([0,0]), report={"hz":30}, poses=(pair,pair))
        execute(c, plan, lambda: True, home=True)
        self.assertEqual(events, ["home",0] + [
            ("LeftArmController/SetEndPose",.01,1), ("RightArmController/SetEndPose",.02,1)]*2)
        self.assertEqual(c.log, ["LeftGripperController/SetPosition","RightGripperController/SetPosition"]*2)
        self.assertTrue(c.released)
        with self.assertRaisesRegex(ValueError,"末端轨迹已变化"):
            verify_expected(plan, dict(points=list(map(list, plan.points)),offsets_ns=list(plan.offsets_ns)))
