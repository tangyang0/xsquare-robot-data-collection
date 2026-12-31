"""Offline fixtures only. Never load ROS or contact a live control endpoint."""

import fcntl, subprocess, sys, tempfile, unittest
from pathlib import Path
from unittest.mock import patch
from takeover import handoff
from control_lease import Lease, stationary


class TestHandoff(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.actions = []
        self.calls = []
        self.mode = 5
        self.silent = False
        self.motion = False
        self.locked = False
        self.recording = False
        self.old = False

    def current(self):
        return dict(
            bound=True,
            powerOK=not self.old,
            plan=1,
            code=[self.mode, 3 if self.mode else 1, 0],
            idle=not self.mode,
            active=self.mode == 3,
        )

    def send(self, cmd):
        self.actions.append(cmd)
        if not self.silent:
            self.mode = 5 if cmd == "startSDK" else 0

    def rpc(self, cmd):
        self.calls.append(cmd)
        if self.locked and cmd == "take_lock":
            raise ValueError("busy")
        return dict(
            active=self.recording,
            physical=False,
            stationary=not self.motion,
            reservation={
                "take_lock": "pending",
                "take_capture": "capture",
                "take_replay": "replay",
            }.get(cmd, ""),
        )

    def sleep(self, t):
        self.now += t

    def exercise(self, target="capture", expected=None):
        return handoff(
            target,
            expected or self.current()["code"],
            self.current,
            self.send,
            self.rpc,
            lambda x: None,
            lambda: self.now,
            self.sleep,
        )

    def test_sdk_to_capture(self):
        self.assertEqual(self.exercise()["reservation"], "capture")
        self.assertEqual(self.actions, ["stopSDK"])

    def test_inference_to_capture(self):
        self.mode = 4
        self.exercise()
        self.assertEqual(self.actions, ["stopInference"])

    def test_tele_to_replay(self):
        self.mode = 3
        self.assertEqual(self.exercise("replay")["reservation"], "replay")
        self.assertEqual(self.actions, ["disable", "startSDK"])

    def test_idle(self):
        self.mode = 0
        self.exercise()
        self.assertFalse(self.actions)

    def test_unknown(self):
        for i in [6, 12, 15]:
            self.mode = i
            with self.assertRaises(ValueError):
                self.exercise()
        self.assertFalse(self.actions)

    def test_no_ack(self):
        self.silent = True
        with self.assertRaises(ValueError):
            self.exercise("replay")
        self.assertEqual(self.actions, ["stopSDK"])
        self.assertNotIn("take_lock", self.calls)

    def test_moving(self):
        self.motion = True
        with self.assertRaises(ValueError):
            self.exercise()
        self.assertNotIn("take_lock", self.calls)

    def test_wrong_state(self):
        with self.assertRaises(ValueError):
            self.exercise(expected=[3, 3, 0])
        self.recording = True
        with self.assertRaises(ValueError):
            self.exercise()
        self.recording = False
        self.old = True
        with self.assertRaises(ValueError):
            self.exercise()
        self.assertFalse(self.actions)

    def test_lock_fails(self):
        self.locked = True
        with self.assertRaises(ValueError):
            self.exercise("replay")
        self.assertEqual(self.actions, ["stopSDK"])

    def test_stale_owner(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "lock"
            subprocess.run(
                [
                    sys.executable,
                    "-c",
                    'import fcntl,sys,os; f=open(sys.argv[1],"w");fcntl.flock(f,fcntl.LOCK_EX);f.write(str(os.getpid()))',
                    str(f),
                ],
                check=True,
            )
            inode = f.stat().st_ino
            lease = Lease(f)
            with patch("control_lease.recycle_console") as recycle:
                lease.acquire()
                lease.renew("capture")
                recycle.assert_not_called()
                self.assertEqual(f.stat().st_ino, inode)
                with f.open("a+") as rival:
                    with self.assertRaises(BlockingIOError):
                        fcntl.flock(rival, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    lease.release()
                    fcntl.flock(rival, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def test_known_console_lock(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test"
            with path.open("a+") as owner:
                fcntl.flock(owner, fcntl.LOCK_EX)
                with patch(
                    "control_lease.recycle_console",
                    side_effect=lambda fd: owner.close() or True,
                ):
                    lease = Lease(path)
                    lease.acquire()
                    self.assertEqual(lease.mode, "pending")
                    lease.release()

    def test_live_unknown_protected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test"
            with path.open("a+") as owner:
                fcntl.flock(owner, fcntl.LOCK_EX)
                with patch("control_lease.subprocess.run") as system:
                    with self.assertRaises(ValueError):
                        Lease(path).acquire()
                    system.assert_not_called()

    def test_stationary(self):
        history = {
            k: [(1, (0.0,) * n), (1.3, (0.0,) * n)]
            for k, n in ((3, 2), (4, 1), (5, 3), (6, 6), (7, 1), (14, 6), (15, 1))
        }
        self.assertTrue(stationary(history, 1.31))
        self.assertFalse(stationary(history, 1.7))
        history[6][-1] = (1.3, (0.02,) * 6)
        self.assertFalse(stationary(history, 1.31))
