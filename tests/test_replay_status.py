import json
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.desktop.motion import DesktopIO


class StatusTests(unittest.TestCase):
    def adapter(self, mode="idle", fault=False, owner=None):
        io = DesktopIO(None, lambda: True)
        io.sdk = Mock()
        io.sdk.call.return_value = SimpleNamespace(json=json.dumps(dict(
            safety=dict(emergency_stop_active=fault, fault_alerts=[]),
            execution=dict(operation_mode=mode, control_owner=owner),
        )))
        self.addCleanup(io.stack.close)
        return io

    def test_no_early_cancel(self):
        io = self.adapter()
        io.health(False)
        self.assertGreaterEqual(io.sdk.call.call_args.kwargs["timeout"], 3)
        for kwargs in [dict(fault=True), dict(mode="sdk"), dict(owner="occupied")]:
            with self.assertRaises(ValueError):
                self.adapter(**kwargs).health(False)

    def test_status_failure_and_expiration_stop_commands(self):
        io = self.adapter(mode="sdk")
        io.session = Mock()
        io.health(True)
        io.last_health = time.monotonic() - 2
        with self.assertRaisesRegex(ValueError, "反馈超时"):
            io.write((0.0,) * 14)
        io.monitor_health()
        io.sdk.call.side_effect = RuntimeError("offline")
        end = time.monotonic() + 2
        while not io.health_error and time.monotonic() < end:
            time.sleep(0.01)
        with self.assertRaisesRegex(RuntimeError, "offline"):
            io.check()
        self.assertTrue(all(call.args[1] == "GetRobotStatus" for call in io.sdk.call.call_args_list))

    def test_no_synchronous_status_in_write(self):
        io = self.adapter(mode="sdk")
        io.session = Mock()
        io.last_health = time.monotonic() - 0.8
        io.write((0.0,) * 14)
        self.assertEqual(len(io.sdk.call.call_args_list), 4)
        self.assertNotIn("GetRobotStatus", [c.args[1] for c in io.sdk.call.call_args_list])

    def test_slow_ack_does_not_skip_or_compress_frames(self):
        from xsquare_data.playback.motion_replay import Plan, run
        from xsquare_data.desktop.motion import hardware
        from tests.test_desktop_motion import config
        from unittest.mock import patch
        io = self.adapter()
        io.ready = Mock()
        io.session = Mock()
        io.hardware = hardware(config())
        q = (0.,) * 14
        io.read = lambda: q
        now = [0.]
        calls = []
        def ack(*args, **kwargs):
            calls.append(now[0])
            now[0] += 0.018 if len(calls) <= 4 else 0.001
        io.sdk.call.side_effect = ack
        def sleep(delay):
            now[0] += delay
        with patch("time.monotonic", side_effect=lambda: now[0]):
            run(Plan((q,)*4, {}, ()), io, lambda: now[0], sleep)
        self.assertEqual(len(calls), 16)
        self.assertEqual([round(x, 3) for x in calls[::4]], [0, 0.072, 0.122, 0.172])

    def test_ambiguous_reply_is_never_retried(self):
        io = self.adapter()
        io.session = Mock()
        io.sdk.call.side_effect = [Mock(), Mock(), TimeoutError("lost ack")]
        with self.assertRaisesRegex(RuntimeError, "RightArmController.SetJointPositions"):
            io.write((0.,)*14)
        self.assertEqual(io.sdk.call.call_count, 3)
        self.assertEqual(io.written, 0)


class ApproachTests(unittest.TestCase):
    def wrist(self, residual=0.0282288):
        # Exercise the historical settling branch: initial < residual <= final.
        # With initial >= final this branch is unreachable for arm axes.
        prior = patch("xsquare_data.desktop.motion.INITIAL_TRACKING_RAD", 0.02)
        prior.start()
        self.addCleanup(prior.stop)
        from tests.test_desktop_motion import config
        from xsquare_data.desktop.motion import hardware
        io = DesktopIO(None, lambda: True)
        self.addCleanup(io.stack.close)
        io.cfg = config()
        io.hardware = hardware(io.cfg)
        io.target = (0.0,)*12 + (-0.0162125, 0.0)
        actual = (0.0,)*12 + (io.target[12] + residual, 0.0)
        io.settling = [(k / 20, actual) for k in range(7)]
        io.checks = Mock()
        io.fk = lambda *_: ((0., 0., 0.), None)
        io.read = lambda: actual
        return io, actual

    def test_settled_roll_requires_real_path_recheck(self):
        io, q = self.wrist()
        io.confirm_arrival(q)
        self.assertEqual(io.settled_axes, (12,))
        io.checks.audit.assert_called_once()
        waypoints = io.checks.audit.call_args.args[2]
        self.assertGreater(len(waypoints), 9)
        self.assertAlmostEqual(waypoints[0][-1], q[12])
        self.assertAlmostEqual(waypoints[-1][-1], io.target[12])

    def test_settled_limits_on_every_arm_and_gripper_axis(self):
        for axis in range(14):
            for delta in (0.02594, 0.0301):
                with self.subTest(axis=axis, delta=delta):
                    io, _ = self.wrist(0)
                    actual = list(io.target)
                    actual[axis] += delta
                    q = tuple(actual)
                    io.read = lambda: q
                    io.settling = [(k / 20, q) for k in range(7)]
                    if delta <= 0.03:
                        io.confirm_arrival(q)
                        self.assertEqual(io.settled_axes, (axis,))
                        io.checks.audit.assert_called_once()
                    else:
                        with self.assertRaises(ValueError):
                            io.confirm_arrival(q)
                        io.checks.audit.assert_not_called()

    def test_grip_rechecks_above_previous_tolerance(self):
        io, _ = self.wrist(0)
        q = io.target[:-1] + (0.009,)
        io.read = lambda: q
        io.settling = [(k / 20, q) for k in range(7)]
        io.confirm_arrival(q)
        self.assertEqual(io.settled_axes, (13,))
        io.checks.audit.assert_called_once()

    def test_wrist_refuses_unsteady_out_of_range_or_collision(self):
        for kind in ("unsteady", "missing", "outside", "collision", "moved", "cancel"):
            with self.subTest(kind=kind):
                io, q = self.wrist(0.03001 if kind == "outside" else 0.02823)
                if kind == "unsteady":
                    io.settling[0] = (0., io.target)
                if kind == "missing":
                    io.settling.clear()
                if kind == "collision":
                    io.checks.audit.side_effect = ValueError("invalid")
                if kind == "moved":
                    io.read = lambda: io.target
                if kind == "cancel":
                    io.permit = lambda: False
                with self.assertRaises(ValueError):
                    io.confirm_arrival(q)
                self.assertFalse(io.settled_axes)

    def test_large_offset_includes_start_and_both_grips(self):
        from tests.test_desktop_motion import config
        from xsquare_data.desktop.motion import Plan, return_to_start, hardware, validate
        cfg = config()
        initial = (0.9,) * 6 + (1.2,) + (-0.9,) * 6 + (0.01,)
        target = (-0.7,) * 6 + (0.05,) + (0.65,) * 6 + (1.1,)
        original = Plan((target,) * 3, {}, ())
        new = return_to_start(original, initial, cfg)
        n = new.report["approach_steps"]
        self.assertEqual(new.points[0], initial)
        self.assertEqual(new.points[n:], original.points)
        self.assertEqual(new.points[n - 1], target)
        validate(new.points, hardware(cfg))
        with self.assertRaises(ValueError):
            return_to_start(original, (float("nan"),) + initial[1:], cfg)

    def test_no_transition_without_actual_arrival(self):
        io = DesktopIO(None, lambda: True)
        io.sdk = Mock()
        io.approach_steps = io.written = 30
        io.target = (0.0,) * 14
        io.read = lambda: (0.2,) * 14
        with self.assertRaisesRegex(ValueError, "左臂 J1 未跟踪到记录起点"):
            io.write(io.target)
        io.sdk.call.assert_not_called()

    def test_settled_wrist_error_is_not_preflight_drift(self):
        from xsquare_data.desktop.motion import match_start
        reference = [0.0] * 14
        q = reference.copy()
        q[11:13] = [-0.0087738, 0.0083923]
        match_start(q, reference, arrived=True)
        with self.assertRaisesRegex(ValueError, "右臂 J5 检查期间"):
            match_start(q, reference)
        q[13] = 0.009
        with self.assertRaisesRegex(ValueError, "右夹爪"):
            match_start(q, reference, arrived=True)
        q[13] = 0.
        q[11] = -LIMITS.tracking.initial_rad
        match_start(q, reference, arrived=True)
        q[11] -= .0001
        with self.assertRaisesRegex(ValueError, "右臂 J5 未跟踪"):
            match_start(q, reference, arrived=True)

class StartReasonTests(unittest.TestCase):
    def test_distinguish_estop_from_fault(self):
        for emergency,alerts,reason in [(True,[],"急停状态"),(False,["fault"],"活动故障")]:
            io = DesktopIO(None,lambda:True)
            io.sdk = Mock()
            io.sdk.call.return_value = SimpleNamespace(json=json.dumps(dict(
                safety=dict(emergency_stop_active=emergency,fault_alerts=alerts))))
            with self.assertRaisesRegex(ValueError,reason):
                io.health(False)
            io.sdk.execute.assert_not_called()
