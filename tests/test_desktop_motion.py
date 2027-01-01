"""Offline desktop replay tests with synthetic recordings and inert devices."""

import csv, json, threading, time, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from xsquare_data.desktop import motion as dm
from xsquare_data.desktop import app as desktop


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

    def configure(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    def home_for_replay(self, client):
        self.events.append("home")

    def audit(self, plan, *, approach=False):
        self.program = plan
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
        self.root = Path(tmp.name).resolve()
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

    def test_missing_core_blocks_only_motion(self):
        from unittest.mock import patch

        self.session = dm.DesktopSession()
        with patch.dict("sys.modules", {"xsquare_robot.desktop": None}):
            with self.assertRaisesRegex(ValueError, "xsquare-robot-core"):
                self.call("check")
        self.assertFalse(self.session.ticket)
        self.assertFalse(self.session.checking)
        self.assertFalse(self.session.active)

    def test_different_robot_has_no_ticket(self):
        self.session = dm.DesktopSession(self.root, FakeIO, device_sn="different")
        with self.assertRaisesRegex(ValueError, "序列号"):
            self.call("check")
        self.assertFalse(self.session.ticket)
        self.assertEqual(FakeIO.events, [])

    def test_desktop_page(self):
        page = desktop.render_page("/replay")
        self.assertIn('id="physical"', page)
        self.assertNotIn('id="physical" hidden', page)
        self.assertIn("真机复现", desktop.render_page("/"))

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

    def test_click_and_factory_home_once(self):
        t = self.call("check", return_to_start=True)["ticket"]
        self.assertFalse(FakeIO.events)
        with self.assertRaisesRegex(ValueError, "复现方式"):
            self.call("start", ticket=t, confirmed=True)
        self.call("start", ticket=t, confirmed=True, return_to_start=True)
        deadline = time.monotonic() + 6
        while self.session.active and time.monotonic() < deadline:
            self.call("hold", ticket=t)
            time.sleep(0.06)
        self.assertFalse(self.session.active, self.session.note)
        self.assertEqual(FakeIO.events[:3], ["home", "audit", "ready"])
        self.assertEqual(FakeIO.events.count("audit"), 1)
        self.assertEqual(FakeIO.events.count("write"), len(self.session.plan.points))
        self.assertIn("复现完成", self.session.note)

    def test_delayed_first_hold_does_not_move_before_signal(self):
        ticket = self.call("check", return_to_start=True)["ticket"]
        self.call("start", ticket=ticket, confirmed=True, return_to_start=True)
        time.sleep(0.65)
        self.assertTrue(self.session.active)
        self.assertFalse(FakeIO.events)
        self.call("hold", ticket=ticket)
        self.assertLessEqual(self.session.deadline-time.monotonic(), dm.LIMITS.timeouts_ms.web_heartbeat/1000)
        self.session.thread.join(2)
        self.assertEqual(FakeIO.events.count("home"),1)
        self.assertFalse(self.session.active)

    def test_lost_heartbeat(self):
        t = self.call("check")["ticket"]
        self.call("start", ticket=t, confirmed=True)
        self.session.thread.join(2)
        self.assertFalse(self.session.active)
        self.assertEqual(FakeIO.events, ["audit"])

    def test_changed_after_check(self):
        t = self.call("check")["ticket"]
        self.session.cfg["motion"]["tcp_mps"] = 0.20
        self.call("start", ticket=t, confirmed=True)
        while self.session.active:
            self.call("hold", ticket=t)
            time.sleep(0.05)
        self.assertNotIn("ready", FakeIO.events)
        self.assertIn("配置变化", self.session.note)

    def test_file_edit_after_planning_blocks_before_takeover(self):
        t = self.call("check", return_to_start=True)["ticket"]
        p = self.p / "follower/right_arm.csv"
        p.write_bytes(p.read_bytes() + b"\n")
        self.call("start", confirmed=True, ticket=t, return_to_start=True)
        while self.session.active:
            self.call("hold", ticket=t)
            time.sleep(0.05)
        self.assertIn("记录已变化", self.session.note)
        self.assertNotIn("ready", FakeIO.events)

    def test_demo_cannot_move(self):
        f = self.p / "episode.json"
        f.write_text(json.dumps(dict(json.loads(f.read_text()), synthetic=True)))
        with self.assertRaises(ValueError):
            self.call("check")
        self.assertFalse(FakeIO.events)

    def test_bad_grip_is_rejected_before_device_connection(self):
        from unittest.mock import patch

        self.session = dm.DesktopSession()
        cfg = config()
        cfg["arms"]["right"]["gripper_open_rad"] = 0.012

        def offline(io):
            io.cfg = cfg

        with (
            patch.object(dm.DesktopIO, "configure", offline),
            patch.object(dm.DesktopIO, "connect") as connect,
        ):
            with self.assertRaisesRegex(ValueError, "右夹爪.*超过硬件上限"):
                self.call("check")
            connect.assert_not_called()
            self.assertFalse(self.session.ticket)

    def test_g1_replay_uses_motor_range(self):
        path = self.p / "follower/right_gripper.csv"
        with path.open() as f:
            records = list(csv.reader(f))
        for opening in (0.7593269, 1.526, -0.029945):
            with self.subTest(opening=opening):
                for row in records[1:]:
                    row[-1] = opening
                with path.open("w",newline="") as f:
                    csv.writer(f).writerows(records)
                plan = dm.plan_for(self.p, config())
                self.assertAlmostEqual(plan.points[-1][13], max(opening,0))
        cfg = config()
        del cfg["motion"]["grip_max"]
        self.assertEqual(dm.hardware(cfg)["arms"]["right"]["gripper_open_rad"],1.526)

    def test_quality_advisory_does_not_mask_motion_fault(self):
        f = self.p / "episode.json"
        m = dict(json.loads(f.read_text()),warnings=["front_camera帧率或间隔异常", "master_left_arm 数据缺失"])
        f.write_text(json.dumps(m))
        self.assertEqual(m["warnings"], dm.plan_for(self.p, config()).report["advisories"])
        m["warnings"].append("right_arm 数据缺失")
        f.write_text(json.dumps(m))
        with self.assertRaisesRegex(ValueError,"right_arm"):
            dm.plan_for(self.p, config())

    def test_wrong_profile_and_limits(self):
        c = config()
        c["arms"]["left"]["gripper_open_rad"] = 0.005
        with self.assertRaises(ValueError):
            dm.plan_for(self.p, c)
        m = json.loads((self.p / "episode.json").read_text())
        m["profile"] = "wheeled"
        (self.p / "episode.json").write_text(json.dumps(m))
        with self.assertRaises(ValueError):
            self.call("check")

    def test_switch_after_save_while_encoding(self):
        import socket
        from xsquare_data.desktop import teach
        rec, session = self.rec, self.session
        rec.capture_task = "demo"
        rec.teaching_owned = rec.running = True
        rec.pending.add("encoding")
        rec.checks = lambda: []
        session.teach_client = object()
        with self.assertRaises(ValueError):
            self.call("check", return_to_start=True)
        rec.db = True
        with self.assertRaises(ValueError):
            self.call("check", switch_teach=True, return_to_start=True)
        self.assertTrue(rec.db)
        rec.db = None
        with patch.object(teach,"claim"), patch.object(teach,"factory") as factory:
            factory.side_effect = [
                dict(state="ready"), dict(state="idle",homed=True), dict(state="idle"),
                dict(state="ready", gravity=[True, True], followers=True),
            ]
            t = self.call("check", switch_teach=True, return_to_start=True)["ticket"]
            factory.assert_not_called()
            self.call("start", ticket=t, confirmed=True, return_to_start=True)
            deadline = time.monotonic() + 6
            while session.active and time.monotonic() < deadline:
                self.call("hold", ticket=t)
                time.sleep(0.06)
            self.assertIn("复现完成",session.note)
            self.assertFalse(rec.teaching_owned)
            self.assertTrue(session.resume_key)
            cfg = dict(hostname=socket.gethostname())
            body = dict(cmd="teach_return",confirmed=True,resume_key=session.resume_key)
            teach.change(rec, session, cfg, session.teach_client, body)
            self.assertTrue(rec.teaching_owned)
            self.assertIsNone(rec.db)
            self.assertEqual(rec.pending, {"encoding"})
            self.assertEqual(rec.capture_task,"demo")
            with self.assertRaises(ValueError):
                teach.change(rec,session,cfg,session.teach_client,body)
            self.assertEqual([c.args[1] for c in factory.call_args_list],
                             ["status","stop","status","start"])

    def test_no_takeover_of_busy_device(self):
        from xsquare_data.desktop import teach
        self.rec.teaching_owned = True
        with patch.object(teach,"claim"), patch.object(teach,"factory", return_value={"state":"busy"}) as f:
            with self.assertRaises(ValueError):
                teach.release_for_replay(self.rec,self.session,lambda: None)
            f.assert_called_once_with(self.session.teach_client,"status")
            self.assertFalse(self.session.resume_key)

    def test_no_motion_busy(self):
        self.rec.db = True
        with self.assertRaises(ValueError):
            self.call("check")
        self.rec.db = None
        self.assertFalse(FakeIO.events)
        self.rec.pending.add("encoding")
        self.assertTrue(self.call("check")["ticket"])
        self.assertEqual(FakeIO.events, ["audit"])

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

    def test_approach_reuses_only_matching_publication(self):
        from xsquare_data.playback.motion_replay import read_step
        io = dm.DesktopIO(self.root, lambda: True)
        goal = (0.,)*14
        io.four = SimpleNamespace(prev=goal)
        delta = dm.INITIAL_TRACKING_RAD + .001
        with patch.object(io, "read", return_value=(delta,)*14) as read:
            self.assertEqual(read_step(io, goal, False), (delta,)*14)
            read.assert_called_once()
            with self.assertRaises(ValueError):
                read_step(io, goal, True)
            with self.assertRaises(ValueError):
                read_step(io, (delta + dm.LIMITS.tracking.moving_rad + .001,)*14, False)
            read.side_effect = ValueError("跟踪偏差过大")
            with self.assertRaisesRegex(ValueError, "跟踪偏差过大"):
                read_step(io, goal, False)

    def test_sdk_routing(self):
        io = dm.DesktopIO(self.root, lambda: True)
        io.last_health = time.monotonic()
        calls = []
        io.sdk = SimpleNamespace(
            message=lambda k, **kw: kw, call=lambda *a, **kw: calls.append(a)
        )
        io.session = SimpleNamespace(
            check=lambda: None, check_result=lambda *args: None
        )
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
