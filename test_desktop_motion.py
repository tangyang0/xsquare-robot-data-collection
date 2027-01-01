"""Offline desktop replay tests with synthetic recordings and inert devices."""

import csv, json, threading, time, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import desktop_motion as dm
import desktop


def config():
    return dict(
        profile="desktop",
        desktop_workcell=True,
        arms={
            s: dict(
                lower=[-1] * 6,
                upper=[1] * 6,
                joint_names=[f"{s}_arm_joint{i}" for i in range(1, 7)],
            )
            for s in dm.SIDES
        },
        motion=dict(grip_max=0.31, joint_rad_s=1.12, joint_rad_s2=3.91, tcp_mps=0.3),
        controllers={
            name: name
            for name in (
                "left_arm_joint",
                "right_arm_joint",
                "left_gripper",
                "right_gripper",
                "safety",
            )
        },
    )


def fixture(folder):
    m = dict(
        profile="desktop",
        state="saved",
        seconds=0.5,
        time_origin_ns=0,
        stats={},
        files={},
    )
    (folder / "follower").mkdir(parents=True)
    for side in dm.SIDES:
        for part in ("arm", "gripper"):
            key = side + "_" + part
            rel = "follower/" + key + ".csv"
            names = (
                config()["arms"][side]["joint_names"]
                if part == "arm"
                else [side + "_arm_gripper"]
            )
            m["files"][key] = dict(csv=rel)
            m["stats"][key] = dict(count=26, max_gap_ms=20)
            with (folder / rel).open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["time_s", "source_ns"] + [k + "_position" for k in names])
                for i in range(26):
                    v = (i + 1) * 0.0003 * (1 if side == "left" else 2)
                    w.writerow([i / 50, i * 20000000] + [v] * len(names))
    (folder / "episode.json").write_text(json.dumps(m))


class FakeIO:
    def __init__(self, root, permit):
        self.cfg = config()
        self.endpoint = "offline"
        self.permit = permit
        self.hardware = dm.hardware(self.cfg)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    def audit(self, plan):
        self.pos = plan.points[0]
        self.events.append("audit")
        return len(plan.points)

    def ready(self):
        self.events.append("ready")

    def check(self):
        dm.require(self.permit(), "stop")

    def read(self):
        return self.pos

    def write(self, q):
        self.events.append("write")
        self.pos = q

    def abort(self):
        self.events.append("abort")


class Tests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.ident = "20270101_000000_abcd/episode_000001"
        self.p = self.root / self.ident
        fixture(self.p)
        self.rec = SimpleNamespace(
            root=self.root,
            db=None,
            pending=set(),
            mutex=threading.RLock(),
            stopping=threading.Event(),
        )
        FakeIO.events = []
        self.session = dm.DesktopSession(self.root, FakeIO)

    def call(self, action, **kw):
        return self.session.handle(
            dict(cmd="physical_" + action, id=self.ident, **kw), self.rec
        )

    def test_desktop_page(self):
        self.assertIn(
            'id="physical" hidden disabled', desktop.render_page("/replay", False)
        )
        self.assertNotIn(
            'id="physical" hidden disabled', desktop.render_page("/replay", True)
        )

    def test_ticket_stop(self):
        t = self.call("check")["ticket"]
        self.assertEqual(FakeIO.events, ["audit"])
        with self.assertRaises(ValueError):
            self.call("start", ticket=t)
        self.call("start", confirmed=True, ticket=t)
        self.call("stop")
        self.session.thread.join(2)
        self.assertFalse(self.session.active)
        self.assertEqual(FakeIO.events, ["audit"])
        with self.assertRaises(ValueError):
            self.call("start", ticket=t, confirmed=True)

    def test_session_holds_then_executes(self):
        t = self.call("check")["ticket"]
        self.call("start", ticket=t, confirmed=True)
        deadline = time.monotonic() + 6
        while self.session.active and time.monotonic() < deadline:
            self.call("hold", ticket=t)
            time.sleep(0.06)
        self.assertFalse(self.session.active, self.session.note)
        self.assertEqual(FakeIO.events[:3], ["audit", "audit", "ready"])
        self.assertEqual(FakeIO.events.count("write"), len(self.session.plan.points))
        self.assertNotIn("abort", FakeIO.events)

    def test_lost_heartbeat(self):
        t = self.call("check")["ticket"]
        self.call("start", ticket=t, confirmed=True)
        self.session.thread.join(2)
        self.assertFalse(self.session.active)
        self.assertEqual(FakeIO.events, ["audit"])

    def test_changed_after_check(self):
        t = self.call("check")["ticket"]
        self.session.cfg["motion"]["grip_max"] = 0.20
        self.call("start", ticket=t, confirmed=True)
        while self.session.active:
            self.call("hold", ticket=t)
            time.sleep(0.05)
        self.assertNotIn("ready", FakeIO.events)
        self.assertIn("配置变化", self.session.note)

    def test_demo_cannot_move(self):
        f = self.p / "episode.json"
        f.write_text(json.dumps(dict(json.loads(f.read_text()), synthetic=True)))
        with self.assertRaises(ValueError):
            self.call("check")
        self.assertFalse(FakeIO.events)

    def test_wrong_profile_and_limits(self):
        c = config()
        c["motion"]["grip_max"] = 0.005
        with self.assertRaises(ValueError):
            dm.plan_for(self.p, c)
        m = json.loads((self.p / "episode.json").read_text())
        m["profile"] = "wheeled"
        (self.p / "episode.json").write_text(json.dumps(m))
        with self.assertRaises(ValueError):
            self.call("check")

    def test_no_motion_busy(self):
        self.rec.db = True
        with self.assertRaises(ValueError):
            self.call("check")
        self.rec.db = None
        self.rec.pending.add("encoding")
        with self.assertRaises(ValueError):
            self.call("check")
        self.assertFalse(FakeIO.events)

    def test_audit_both_arms_and_jaws(self):
        plan = dm.plan_for(self.p, config())
        calls = []
        checks = SimpleNamespace(audit=lambda *args: calls.append(args))

        def fk(q, arm):
            return q[:3], None

        n = dm.audit_path(plan.points, plan.points[0], config(), fk, checks)
        self.assertGreaterEqual(n, len(plan.points))
        cfg, start, arms, jaws = calls[0]
        a = plan.points[-1]
        self.assertEqual(arms[-1], list(a[:6] + a[7:13]))
        self.assertEqual(jaws[-1], [a[6], a[13]])
        self.assertEqual(len(jaws), len(arms))
        with self.assertRaises(ValueError):
            dm.audit_path(plan.points, (0.2,) * 14, config(), fk, checks)
        with patch.object(checks, "audit", side_effect=RuntimeError("collision")):
            with self.assertRaises(RuntimeError):
                dm.audit_path(plan.points, plan.points[0], config(), fk, checks)

    def test_sdk_routing(self):
        io = dm.DesktopIO(self.root, lambda: True)
        io.last_health = time.monotonic()
        calls = []
        io.sdk = SimpleNamespace(
            message=lambda k, **kw: kw, call=lambda *a, **kw: calls.append(a)
        )
        io.session = SimpleNamespace(check=lambda: None, _check=lambda *args: None)
        io.write(tuple(i / 100 for i in range(14)))
        self.assertEqual(
            [a[0] for a in calls],
            [
                "LeftArmController",
                "LeftGripperController",
                "RightArmController",
                "RightGripperController",
            ],
        )
        self.assertEqual(calls[2][3]["positions"], [i / 100 for i in range(7, 13)])
        io.permit = lambda: False
        with self.assertRaises(ValueError):
            io.write((0.0,) * 14)
        self.assertEqual(len(calls), 4)


if __name__ == "__main__":
    unittest.main()
