import time, threading, unittest
from pathlib import Path
from unittest.mock import patch
from xsquare_data.playback.replay_session import Session, fixed
from xsquare_data.wheeled.replay_worker import execute
from xsquare_data.playback.motion_replay import Plan
from tests.test_replay import FakeConsole


class WorkerConsole(FakeConsole):
    def __init__(self):
        super().__init__()
        self.hardware.update(motion_enabled=True, physical_setup_confirmed=True)
        self.claimed = False
        self.released = False

    def rpc(self, name, body, timeout):
        if name == "RobotStatus/GetRobotStatus":
            return dict(
                safety=dict(emergency_stop_active=False),
                execution=dict(operation_mode="sdk"),
            )
        return super().rpc(name, body, timeout)

    def joints(self, side, wait=0):
        return super().joints(side)

    def claim(self):
        self.claimed = True
        return self.owner

    def require(self, token):
        assert token == self.owner

    def keepalive(self, token):
        self.require(token)

    def release(self):
        self.released = True

    def start_job(self, name, worker):
        def run():
            worker(self.job)
            self.job["state"] = "succeeded"

        self.job = {"stop": threading.Event(), "thread": threading.Thread(target=run)}
        self.job["thread"].start()


class Tests(unittest.TestCase):
    def setUp(self):
        self.s = Session()
        self.root = Path("/offline")
        self.id = "20261231_200110_8c89/episode_000001"
        self.s.folder = self.root / self.id
        self.s.ticket = "mock"
        self.s.ref = {}
        self.s.first = (0.0,) * 14
        self.s.expiry = time.monotonic() + 30
        self.lock = threading.RLock()
        self.body = dict(ticket="mock", id=self.id, confirmed=True)
        self.plan = Plan(tuple((i * 0.001,) * 14 for i in range(4)), {}, ())

    def send(self, cmd):
        return self.s.command(cmd, self.body, self.root, lambda *_: True, self.lock)

    def test_start_hold_release(self):
        with patch("xsquare_data.playback.replay_session.subprocess.Popen") as launch:
            self.assertTrue(self.send("start")["active"])
            self.send("hold")
            self.send("stop")
            with self.assertRaises(ValueError):
                self.send("hold")
            self.s.thread.join(1)
            self.assertFalse(self.s.active)
            launch.assert_not_called()

    def test_disconnect(self):
        with patch("xsquare_data.playback.replay_session.subprocess.Popen") as launch:
            self.send("start")
            self.s.thread.join(1)
            self.assertFalse(self.s.active)
            launch.assert_not_called()

    def test_expiry(self):
        self.s.expiry = 0
        with self.assertRaises(ValueError):
            self.send("start")

    def test_reject(self):
        for k, v in [("ticket", "bad"), ("id", "bad"), ("confirmed", False)]:
            with patch.dict(self.body, {k: v}):
                with self.assertRaises(ValueError):
                    self.send("start")

    def test_fixed(self):
        ref = {3: (0, 0), 4: (0.4,), 5: (0, 0, 0)}
        latest = {i: [1.0] for i in range(16)}
        joints = {i: [(0.65, (0.0,) * 6), (1.0, (0.0,) * 6)] for i in (6, 14)}
        fixed(ref, ref, joints, latest, self.s.first, 1.0)
        with self.assertRaises(ValueError):
            fixed(ref, ref, joints, latest, self.s.first, 1.3)
        with self.assertRaises(ValueError):
            fixed(ref, ref, joints, latest, (0.1,) * 14, 1.0)

    def test_worker_mock(self):
        c = WorkerConsole()
        execute(c, self.plan, lambda: True)
        self.assertTrue(c.claimed and c.released)
        self.assertEqual(len(c.log), 16)

    def test_abort_before_claim(self):
        c = WorkerConsole()
        c.pos["Right"][3] = 0.2
        with self.assertRaises(ValueError):
            execute(c, self.plan, lambda: True)
        self.assertFalse(c.claimed or c.log)
