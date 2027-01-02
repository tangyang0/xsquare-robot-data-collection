"""Native four-channel clock, with no real controller calls."""

import csv
import json
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from tests.test_desktop_motion import config, fixture
from xsquare_data.desktop import motion as dm
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.desktop.source_replay import execute, play, validate_source, NextTargetPending, TRACKING_RAD


def model():
    return {
        s + "_arm_" + k: [-1, 1, 5, None if k == "gripper" else 10]
        for s in ("left", "right")
        for k in ["gripper"] + [f"joint{i}" for i in range(1, 7)]
    }


@patch.dict(os.environ, {"XSQUARE_DESKTOP_FOUR": "1"})
class NativeTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        fixture(self.root)
        self.cfg = config()
        self.cfg["containers"] = {"tools": "mock"}

    def test_short_aligned_record_uses_real_frames(self):
        meta = self.root / "episode.json"
        m = json.loads(meta.read_text())
        m.update(seconds=.1, alignment=dict(hz=30, frames=4))
        for path in (self.root / "follower").glob("*.csv"):
            with path.open() as f:
                header = next(csv.reader(f))
            m["stats"][path.stem].update(count=4, max_gap_ms=101)
            with path.open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(header + ["frame"])
                for i, t in enumerate((0, 33333333, 66666667, 100000000)):
                    row = [0.] * (len(header)-2)
                    if path.stem.endswith("_gripper"):
                        row[header.index(path.stem.replace("_gripper", "_arm_gripper_position"))-2] = (-.001, .01, .03, .02)[i]
                    w.writerow([t/1e9, t] + row + [i])
        meta.write_text(json.dumps(m))
        with patch("xsquare_data.playback.grid.align_targets", side_effect=AssertionError):
            plan = dm.plan_for(self.root, self.cfg)
        for axis in (6, 13):
            self.assertEqual([q[axis] for q in plan.points], [0., .01, .03, .02])
        self.assertEqual(plan.report["duration_s"], .1)
        validate_source(plan, model())
        f = self.root / "follower/right_arm.csv"
        f.write_text(f.read_text().replace("0.1,100000000,", "0.3,300000000,"))
        with self.assertRaisesRegex(ValueError, "断流"):
            dm.plan_for(self.root, self.cfg)

    def test_source_order_and_absolute_deadlines(self):
        for path in (self.root / "follower").glob("*.csv"):
            with path.open() as f:
                rows = list(csv.reader(f))
            rows[3][:2] = ["0.041000013", "41000013"]
            with path.open("w", newline="") as f:
                csv.writer(f).writerows(rows)
        with patch("xsquare_data.playback.timing.fit", side_effect=AssertionError):
            plan = dm.plan_for(self.root, self.cfg)
        self.assertEqual(plan.offsets_ns[2], 41000013)
        self.assertEqual(plan.points[0], (0.0003,) * 7 + (0.0006,) * 7)
        self.assertEqual(plan.report["retime_passes"], 0)
        validate_source(plan, model())
        clock = [10000000000]
        calls = []

        def wait(s):
            clock[0] += round(s * 1e9)

        def send(q, io, *, expires):
            calls.append((clock[0] - 10000000000, q))
            self.assertGreater(expires, clock[0])
            wait(0.001)
            return clock[0]

        io = SimpleNamespace(
            check=Mock(),
            progress=Mock(),
            four=SimpleNamespace(send=send),
            read=lambda: (0.0,) * 14,
        )
        elapsed = play(plan, io, clock=lambda: clock[0], sleep=wait)
        self.assertEqual(calls, list(zip(plan.offsets_ns, plan.points)))
        self.assertAlmostEqual(elapsed, 0.501)
        with self.assertRaisesRegex(ValueError, "固定周期"):
            dm.run(plan, io)
        with self.assertRaisesRegex(ValueError, "不能修改"):
            dm.return_to_start(plan, plan.points[0], self.cfg)
        calls.clear()
        with self.assertRaisesRegex(ValueError, "过期"):
            play(plan, io, clock=lambda: clock[0], sleep=lambda s: wait(s + 0.04))
        self.assertEqual(len(calls), 1)

    def test_misaligned_timestamp_no_fallback(self):
        f = self.root / "follower/right_gripper.csv"
        f.write_text(f.read_text().replace("0.02,20000000,", "0.02,20000001,"))
        with self.assertRaisesRegex(ValueError, "时间戳不一致"):
            dm.plan_for(self.root, self.cfg)

    def test_separate_approach_and_source_path(self):
        plan = dm.plan_for(self.root, self.cfg)
        io = dm.DesktopIO(None, lambda: True)
        io.read = Mock(return_value=plan.points[0])
        io.cfg = self.cfg
        io.fk = lambda q, arm: ((0, 0, 0), None)
        io.verify_configuration = Mock()
        io.checks = Mock()
        io.ready = Mock()
        native = model()
        native["left_arm_joint1"][2] = 0.0
        with (
            patch(
                "xsquare_data.desktop.source_replay.device_model", return_value=native
            ),
            self.assertRaisesRegex(ValueError, "left_arm_joint1"),
        ):
            io.audit(plan, approach=True)
        with self.assertRaisesRegex(ValueError, "未完成路径检查"):
            execute(plan, io)
        io.ready.assert_not_called()
        with patch(
            "xsquare_data.desktop.source_replay.device_model", return_value=model()
        ):
            io.audit(plan, approach=True)
        self.assertEqual(io.approved_source.points, plan.points)
        self.assertIsNone(io.program)
        self.assertEqual(
            io.checks.audit.call_args.args[2][-1],
            list(plan.points[-1][:6] + plan.points[-1][7:13]),
        )
        self.assertEqual(
            io.checks.audit.call_args.args[3][-1],
            [plan.points[-1][6], plan.points[-1][13]],
        )
        io.four = Mock()
        io.read = Mock(side_effect=ValueError("stop"))
        io.abort = Mock()
        with (
            patch("xsquare_data.desktop.source_replay.run") as runner,
            self.assertRaisesRegex(ValueError, "stop"),
        ):
            execute(io.approved_source, io)
        runner.assert_not_called()
        io.ready.assert_called_once()
        io.abort.assert_called_once()
        io.four.send.assert_not_called()

    def test_no_application_speed_caps(self):
        # Stationary arms and >0.6 rad/s jaw motion within mock model.
        points = tuple(
            tuple((i * 0.02 if k % 7 == 6 else 0.0) for k in range(14))
            for i in range(26)
        )
        plan = dm.Plan(points, {}, (), tuple(i * 20000000 for i in range(26)))
        validate_source(plan, model())
        native = model()
        native["left_arm_gripper"][2] = 0.9
        # Model dynamics are metadata. Source replay does not apply a
        # position-difference speed or acceleration cap to recorded targets.
        validate_source(plan, native)
        native["left_arm_joint1"][3] = 0.01
        validate_source(dm.plan_for(self.root, self.cfg), native)
        native["left_arm_gripper"][1] = 0.4
        with self.assertRaisesRegex(ValueError, "原厂位置范围"):
            validate_source(plan, native)
        native = model()
        native["left_arm_joint1"][3] = 0
        with self.assertRaisesRegex(ValueError, "原厂模型参数无效"):
            validate_source(plan, native)

    def test_source_preserves_arm_and_jaw_targets_without_redistribution(self):
        stamps = (0, 33333333, 66666667, 100000000)
        io = SimpleNamespace(cfg=self.cfg)
        for axis in (0, 6, 9, 13):
            for change in (.001, LIMITS.trajectory.adjacent_target_rad + .01):
                pts = tuple(tuple(change if k == axis and i < 2 else 0.
                                  for k in range(14)) for i in range(4))
                plan = dm.Plan(pts, {"hz": 30}, (), stamps)
                session = dm.DesktopSession()
                with patch.object(dm, "recording_id", return_value=(1,)), \
                     patch.object(dm, "plan_for", return_value=plan), \
                     patch("xsquare_data.desktop.source_replay.device_model", return_value=model()):
                    if change > LIMITS.trajectory.adjacent_target_rad:
                        with self.assertRaisesRegex(ValueError, "相邻目标变化"):
                            session.source_plan(self.root, io, (1,))
                        self.assertIsNone(session.cached_plan)
                    else:
                        self.assertIs(session.source_plan(self.root, io, (1,)), plan)
                    self.assertEqual((plan.points, plan.offsets_ns), (pts, stamps))

    def test_adjacent_target_limit_is_independent_of_feedback(self):
        pts = ((0.,) * 14, (0.,) * 13 + (.002,))
        plan = dm.Plan(pts, {"hz": 30}, (), (0, 33333333))
        for limit, tracking in ((.001, .01), (.003, .001)):
            config = LIMITS._replace(trajectory=LIMITS.trajectory._replace(adjacent_target_rad=limit))
            with patch("xsquare_data.desktop.source_replay.LIMITS", config), patch(
                "xsquare_data.desktop.source_replay.TRACKING_RAD", tracking
            ):
                if limit < .002:
                    with self.assertRaisesRegex(ValueError, "右夹爪.*相邻目标变化上限 0.001"):
                        validate_source(plan, model())
                else:
                    validate_source(plan, model())

    def test_stall_does_not_batch_or_skip_frames(self):
        plan = dm.plan_for(self.root, self.cfg)
        clock = [0]
        sent = []

        def wait(s):
            clock[0] += round(s * 1e9) + (21_000_000 if len(sent) == 1 else 0)

        def send(q, io, *, expires):
            sent.append(clock[0])
            return clock[0]

        io = SimpleNamespace(
            check=Mock(),
            progress=Mock(),
            four=SimpleNamespace(send=send),
            read=lambda: (0.0,) * 14,
        )
        elapsed = play(plan, io, clock=lambda: clock[0], sleep=wait)
        self.assertEqual(len(sent), len(plan.points))
        self.assertGreaterEqual(min(b - a for a, b in zip(sent, sent[1:])), 20_000_000)
        self.assertAlmostEqual(elapsed, 0.521)

    def test_late_receipt_is_not_late_publication(self):
        plan = dm.plan_for(self.root, self.cfg)
        now = [0]
        sent = []
        def wait(s):
            now[0] += round(s * 1e9)
        def send(q, io, *, expires):
            sent.append(now[0])
            wait(0.012)
            return sent[-1]
        io = SimpleNamespace(check=Mock(), progress=Mock(),
            four=SimpleNamespace(send=send), read=lambda: (0.,)*14)
        play(plan, io, clock=lambda: now[0], sleep=wait)
        self.assertEqual(sent, list(plan.offsets_ns))
        io.four.send = Mock(side_effect=TimeoutError("发布超时"))
        with self.assertRaisesRegex(TimeoutError, "发布超时"):
            play(plan, io, clock=lambda: now[0], sleep=wait)
        io.four.send.assert_called_once()

    def test_grid_original_targets_absolute_schedule(self):
        stamps = [round(i*1e9/30) for i in range(1137)]
        pts = [(0.,)*13 + ((.08 if i%2 else .04),) for i in range(len(stamps))]
        plan = SimpleNamespace(report={"hz":30}, offsets_ns=stamps, points=pts)
        now = [0]
        sent = []
        def wait(t):
            now[0] += round(t*1e9)
        def send(q, io, *, expires):
            sent.append((now[0],q))
            wait(.019 if len(sent)%3 == 0 else .001)
            published = now[0]
            wait(.004)
            self.assertLess(now[0], expires)
            return published
        io = SimpleNamespace(four=SimpleNamespace(send=send), check=Mock(),
            progress=Mock(), read=lambda: sent[-1][1] if sent else pts[0])
        elapsed = play(plan,io,clock=lambda:now[0],sleep=wait)
        self.assertEqual(sent,list(zip(stamps,pts)))
        self.assertAlmostEqual(elapsed,stamps[-1]/1e9+.018)

    def test_grid_overrun_never_bursts(self):
        plan = SimpleNamespace(report={"hz":30},offsets_ns=[0,33333333],points=[(0.,)*14]*2)
        now = [0]
        def send(q, io, *, expires):
            now[0] += 35000000
            return 5000000
        io = SimpleNamespace(four=SimpleNamespace(send=Mock(side_effect=send)),
            check=Mock(),read=lambda:plan.points[0],progress=Mock())
        with self.assertRaises(NextTargetPending):
            play(plan,io,clock=lambda:now[0])
        io.four.send.assert_called_once()

    def test_grid_lag_stops_at_due_time_without_pausing(self):
        now = [0]
        def wait(s):
            now[0] += round(s*1e9)
        plan = SimpleNamespace(report={"hz":30}, offsets_ns=[0,33333333],
            points=[(0.,)*14, (0.,)*9+(-.02,)+(0.,)*4])
        io = SimpleNamespace(four=SimpleNamespace(send=Mock(return_value=0)),
            check=Mock(),progress=Mock(),ages=[.005]*14,
            read=lambda:(0.,)*9+(TRACKING_RAD-.01,)+(0.,)*4)
        with self.assertRaisesRegex(NextTargetPending,"右臂 J3"):
            play(plan,io,clock=lambda:now[0],sleep=wait)
        io.four.send.assert_called_once()
        self.assertEqual(now[0],33333333)

    def test_preview_cache_binds_trajectory_and_config(self):
        session = dm.DesktopSession()
        io = SimpleNamespace(cfg=self.cfg, fk=Mock())
        plan = SimpleNamespace(offsets_ns=[0, 33_333_333])
        with patch.object(dm, "recording_id", return_value=(1,)), \
             patch.object(dm, "plan_for", return_value=plan) as read, \
             patch("xsquare_data.desktop.source_replay.device_model", return_value={}), \
             patch("xsquare_data.desktop.source_replay.validate_source"):
            for _ in range(2):
                self.assertIs(session.source_plan(self.root,io,(1,)),plan)
            self.assertEqual(read.call_count,1)
            io.cfg = dict(self.cfg, device_sn="different")
            session.source_plan(self.root,io,(1,))
            self.assertEqual(read.call_count,2)
            with self.assertRaisesRegex(ValueError, "记录已变化"):
                session.source_plan(self.root,io,(2,))

    def test_stop_sending_on_prospective_error(self):
        from xsquare_data.desktop.source_replay import NextTargetPending, ReplayStopped
        plan = dm.plan_for(self.root, self.cfg)
        io = Mock(approved_source=plan, program=None)
        with patch("xsquare_data.desktop.source_replay.play", side_effect=NextTargetPending("J3")), \
             patch("xsquare_data.desktop.source_replay.confirm_rest") as rest:
            with self.assertRaises(ReplayStopped):
                execute(plan, io)
            io.abort.assert_not_called()
            io.four.send.assert_not_called()
            rest.side_effect = ValueError("stale")
            with self.assertRaisesRegex(ValueError, "stale"):
                execute(plan, io)
            io.abort.assert_called_once()

    def test_rest_requires_new_feedback_from_every_channel(self):
        from xsquare_data.desktop.source_replay import confirm_rest
        io = Mock(feedback_speeds=[0.]*14)
        io.four.prev = (0.,)*14
        now = [100.]
        def sleep(dt):
            now[0] += dt
        def feedback():
            io.feedback_stamps = [now[0]-.01]*4
            if frozen:
                io.feedback_stamps[3] = 100.
            return io.four.prev
        io.read.side_effect = feedback
        with patch("xsquare_data.desktop.source_replay.time.time", side_effect=lambda: now[0]):
            frozen = False
            confirm_rest(io, clock=lambda:now[0], sleep=sleep)
            frozen = True
            with self.assertRaises(ValueError):
                confirm_rest(io, clock=lambda:now[0], sleep=sleep)
        io.four.send.assert_not_called()

    def test_g1_rest_velocity_bin_requires_stable_position(self):
        from xsquare_data.desktop.source_replay import confirm_rest
        io = Mock(feedback_speeds=[0.]*14)
        io.feedback_speeds[6] = -0.02197838
        io.feedback_speeds[13] = 0.02197838
        io.four.prev = (0.,)*14
        now = [100.]
        def sleep(dt):
            now[0] += dt
        def feedback():
            io.feedback_stamps = [now[0]-.01]*4
            return (0.,)*13 + (span*(int(now[0]*100)%2),)
        io.read.side_effect = feedback
        with patch("xsquare_data.desktop.source_replay.time.time", side_effect=lambda: now[0]):
            span = 0.00038147
            confirm_rest(io, clock=lambda:now[0], sleep=sleep)
            span *= 2
            with self.assertRaisesRegex(ValueError, "右夹爪"):
                confirm_rest(io, clock=lambda:now[0], sleep=sleep)
            span = 0.
            io.feedback_speeds[2] = .02197838
            with self.assertRaisesRegex(ValueError, "左臂 J3"):
                confirm_rest(io, clock=lambda:now[0], sleep=sleep)
        io.four.send.assert_not_called()

    def test_aligned_motion_needs_no_video_files(self):
        import json
        from xsquare_data.playback.grid import ticks
        stamps = ticks(0, 500000000)
        f = self.root / "episode.json"
        meta = json.loads(f.read_text())
        meta["alignment"] = {"hz": 30, "frames": len(stamps)}
        for path in (self.root / "follower").glob("*.csv"):
            with path.open() as src:
                rows = list(csv.reader(src))
            with path.open("w", newline="") as dst:
                writer = csv.writer(dst)
                writer.writerow(["frame"] + rows[0])
                for i,t in enumerate(stamps):
                    writer.writerow([i,t/1e9,t]+rows[i+1][2:])
            meta["stats"][path.stem]["count"] = len(stamps)
        f.write_text(json.dumps(meta))
        plan = dm.plan_for(self.root,self.cfg)
        self.assertEqual(plan.offsets_ns, tuple(stamps))
        self.assertEqual(plan.points[0], (0.0003,)*7 + (0.0006,)*7)
        path = self.root/"follower/right_gripper.csv"
        path.write_text(path.read_text().replace(",33333333,",",33333334,"))
        with self.assertRaisesRegex(ValueError,"四路运动时间轴"):
            dm.plan_for(self.root,self.cfg)
