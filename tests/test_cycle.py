"""Offline tests of the two sides of the wheeled recording API."""

import importlib
import sys
import unittest
from unittest.mock import Mock, patch
from xsquare_data.recording import recorder


class Recording(unittest.TestCase):
    def setUp(self):
        self.s = dict(
            available=True,
            powerOK=True,
            masterReady=True,
            zero=True,
            bound=True,
            active=True,
            mode=2,
            code=[3, 3, 0],
        )
        self.ops = []

    def fake_capture(self):
        for name, value in dict(
            profile="wheeled", capture_task="task", running=True, capture_lock=None, preparing="",
            prepare_timer=None, db=None, reference={"ok": True},
            home_reason=lambda: "", checks=lambda: [], free=lambda: 15,
            prepare=Mock(), claim=Mock(), vendor_home=Mock(),
        ).items():
            p = patch.object(recorder, name, value)
            p.start()
            self.addCleanup(p.stop)
        self.addCleanup(recorder.release_capture)
        return "a" * 32

    def test_capture_blocks_replay_until_matching_cancel_or_timeout(self):
        attempt = self.fake_capture()
        req = recorder.request
        res = req(dict(cmd="prepare", task="task", attempt=attempt))
        self.assertEqual(res["prepared"], attempt)
        timer = recorder.prepare_timer
        owner = recorder.capture_lock
        for cmd in ("prepare", "physical_check", "physical_start", "record"):
            with self.assertRaises(ValueError):
                req(dict(cmd=cmd, attempt="b" * 32))
        recorder.vendor_home.assert_not_called()
        req(dict(cmd="cancel_prepare", attempt="b" * 32))
        owner.close.assert_not_called()
        req(dict(cmd="cancel_prepare", attempt=attempt))
        owner.close.assert_called_once()
        req(dict(cmd="prepare", task="task", attempt="c" * 32))
        timer.function(*timer.args)
        self.assertEqual(recorder.preparing, "c" * 32)
        recorder.prepare_timer.function(*recorder.prepare_timer.args)
        self.assertIsNone(recorder.capture_lock)

    def test_home_rejected_and_start_failure_release(self):
        attempt = self.fake_capture()
        for action in ("vendor_home", "begin", "prepare"):
            recorder.claim.return_value = owner = Mock()
            with patch.object(recorder, action, side_effect=ValueError("unavailable")):
                with self.assertRaisesRegex(ValueError, "unavailable"):
                    recorder.request(dict(cmd="prepare", task="task", attempt=attempt))
                    recorder.request(dict(cmd="record", attempt=attempt, task="task"))
            owner.close.assert_called_once()
            self.assertIsNone(recorder.capture_lock)

    def test_record_keeps_claim_through_save(self):
        attempt = self.fake_capture()
        recorder.request(dict(cmd="prepare", task="task", attempt=attempt))
        owner = recorder.capture_lock
        timer = recorder.prepare_timer
        from pathlib import Path
        with (
            patch.object(recorder, "start", 0, create=True),
            patch.object(recorder, "folder", Path("/offline/demo"), create=True),
            patch.object(recorder, "label", "task", create=True),
            patch.object(recorder, "alerts", set(), create=True),
            patch.object(recorder, "counts", [0], create=True),
            patch.object(recorder, "failures", {}),
            patch.object(recorder, "begin", side_effect=lambda task: setattr(recorder, "db", Mock())),
        ):
            recorder.request(dict(cmd="record", task="task", attempt=attempt))
            timer.function(*timer.args)
            owner.close.assert_not_called()
            recorder.request(dict(cmd="save", episode="demo"))
            owner.close.assert_called_once()
            self.assertIsNone(recorder.capture_lock)

    def test_no_recorder_reservation_routes(self):
        with (
            patch.object(recorder, "running", True),
            patch.object(recorder, "profile", "wheeled"),
        ):
            for cmd in (
                "take_capture",
                "take_replay",
                "take_lock",
                "take_release",
                "take_wait",
            ):
                with self.assertRaises(ValueError):
                    recorder.request({"cmd": cmd})

    def test_leader_status_and_review_do_not_control(self):
        with (
            patch(
                "xsquare_data.site_config.wheeled",
                return_value={"robot_ip": "127.0.0.1"},
            ),
            patch("pathlib.Path.read_text", return_value="offline"),
            patch("ssl.create_default_context"),
            patch("urllib.request.build_opener"),
        ):
            leader = importlib.import_module("xsquare_data.wheeled.leader")
        self.addCleanup(sys.modules.pop, leader.__name__, None)
        with (
            patch.object(leader, "send") as send,
            patch.object(leader, "current", return_value=self.s),
            patch.object(leader, "robot") as rpc,
        ):
            rpc.return_value = dict(physical=False, active=False)
            leader.command("status", "", "page")
            for cmd in ("takeover_capture", "takeover_replay", "release_reservation"):
                with self.assertRaises(ValueError):
                    leader.command(cmd, "", "page")
            with self.assertRaises(ValueError):
                leader.physical(dict(cmd="physical_start", confirmed=True))
            leader.opener.open.assert_not_called()
            sdk = dict(self.s, code=[5, 3, 0], active=False, plan=1)
            with patch.object(leader, "current", side_effect=[sdk, self.s]):
                with patch("json.load", return_value={"ticket": "stale"}):
                    result = leader.physical(dict(cmd="physical_check"))
            self.assertFalse(result["ticket"])
            self.assertTrue(result["reasons"])
            send.assert_not_called()

    def test_handoff_is_explicit_and_task_bound(self):
        self.fake_capture()
        with (patch("xsquare_data.site_config.wheeled", return_value={"robot_ip":"127.0.0.1"}),
              patch("pathlib.Path.read_text", return_value="offline"),
              patch("ssl.create_default_context"), patch("urllib.request.build_opener")):
            leader = importlib.import_module("xsquare_data.wheeled.leader")
        self.addCleanup(sys.modules.pop, leader.__name__, None)
        self.s.update(plan=1, idle=False)
        def disable(cmd):
            self.assertEqual(cmd, "disable")
            self.s.update(active=False, idle=True, code=[0,1,0])
        with (patch.object(leader, "current", return_value=self.s),
              patch.object(leader, "send", side_effect=disable) as send,
              patch.object(leader, "robot", return_value=dict(
                  physical=False, active=False, capture_task="task", exporting=1)),
              patch("json.load", return_value={"ticket":"abc"}),
              patch.object(leader, "cycle", return_value={}) as cycle):
            result = leader.physical(dict(cmd="physical_check",mode="end_pose"))
            self.assertTrue(result["switch_teach"])
            send.assert_not_called()
            with self.assertRaises(ValueError):
                leader.physical(dict(cmd="physical_switch", ticket="wrong", confirmed=True))
            reply = leader.physical(dict(cmd="physical_switch", ticket="abc", confirmed=True))
            send.assert_called_once_with("disable")
            with self.assertRaises(ValueError):
                leader.command("home", "", "page", resume="stale")
            leader.command("home", "", "page", resume=reply["resume_key"])
            self.assertFalse(cycle.call_args.kwargs["record"])
            self.assertEqual(cycle.call_args.args[0], "task")
            self.assertFalse(leader.resume_key)

    def test_raw_setting_for_next_episode(self):
        self.fake_capture()
        with patch.object(recorder, "keep_raw_data", False):
            self.assertTrue(recorder.request(dict(cmd="set_raw", enabled=True))["keep_raw_data"])
            with patch.object(recorder, "db", Mock()), self.assertRaises(ValueError):
                recorder.request(dict(cmd="set_raw", enabled=False))
            self.assertTrue(recorder.keep_raw_data)
