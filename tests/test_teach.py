import sys
import socket
import tempfile
import threading
import unittest
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
from pathlib import Path

from xsquare_data.ros.desktop_teach import classify, request_for
from xsquare_data.desktop.teach import change


class Teaching(unittest.TestCase):
    def test_factory_request(self):
        cls = Obj(
            Request=lambda: Obj(
                task_operation_request=Obj(tele_operation_task_request=Obj())
            )
        )
        req = request_for(cls, "start")
        t = req.task_operation_request.tele_operation_task_request
        self.assertTrue(req.task_operation_request.need_homing)
        self.assertEqual(
            (
                req.operation_type,
                req.task_type,
                t.type,
                t.tele_mode,
                t.teleoperator_type,
            ),
            (1, 3, 2, 2, 1),
        )
        resume = request_for(cls, "resume")
        self.assertEqual(resume.operation_type, 1)
        self.assertFalse(resume.task_operation_request.need_homing)
        self.assertFalse(request_for(cls, "stop").task_operation_request.need_homing)

    def test_feedback(self):
        feedback = dict(
            task=[3, 3, 0],
            tele=[2, 2],
            mode=13,
            ready=True,
            planner=3,
            gravity=[True, True],
            followers=True,
            hardware=True,
            safety=True,
            emergency=False,
            fault=0,
        )
        self.assertEqual(classify(feedback), "ready")
        for bad in [
            dict(gravity=[True, False]),
            dict(mode=1),
            dict(task=[5, 3, 0]),
            dict(followers=False),
        ]:
            self.assertNotEqual(classify(feedback | bad), "ready")
        with self.assertRaises(ValueError):
            classify(feedback | dict(emergency=True))

    def test_joint_mode_after_replay(self):
        after = dict(
            task=[0, 1, 0], tele=[0, 0], mode=4, ready=True,
            sdk=2, planner=3, gravity=[False, False], followers=False,
            hardware=True, safety=True, emergency=False, fault=0,
        )
        self.assertEqual(classify(after), "idle")
        for change in (
            dict(sdk=0), dict(sdk=1), dict(sdk=3), dict(task=[5, 3, 0]),
            dict(gravity=[False, True]), dict(tele=[2, 2]), dict(followers=True),
            dict(ready=False), dict(planner=2), dict(mode=9),
        ):
            self.assertEqual(classify(after | change), "busy")
        self.assertEqual(classify(after | dict(mode=1, sdk=1)), "busy")
        with self.assertRaises(ValueError):
            classify(after | dict(emergency=True))

    def test_cartesian_idle_after_replay(self):
        after = dict(task=[0,1,0], sdk=2, tele=[0,0], mode=6, ready=True,
                     planner=3, gravity=[False,False], followers=True,
                     hardware=True, safety=True, emergency=False, fault=0)
        self.assertEqual(classify(after), "idle")
        for change in (dict(sdk=0), dict(sdk=1), dict(sdk=3), dict(task=[5,3,0]),
                       dict(tele=[2,2]), dict(gravity=[True,False]), dict(followers=False),
                       dict(ready=False), dict(planner=2), dict(mode=13)):
            self.assertEqual(classify(after | change), "busy")
        for change in (dict(emergency=True), dict(fault=1), dict(safety=False)):
            with self.assertRaises(ValueError):
                classify(after | change)

    def test_record_only_after_verified(self):
        rec = Obj(
            mutex=threading.RLock(),
            db=None,
            running=True,
            stopping=threading.Event(),
            storage_check=Mock(),
            checks=lambda: [],
            begin=Mock(), capture_task="demo", teaching_owned=False,
        )
        session = Obj(active=False, checking=False, ticket="stale")
        args = (
            rec,
            session,
            dict(hostname=socket.gethostname()),
            "fake",
            dict(cmd="teach_record", confirmed=True, task="demo"),
        )
        with (
            tempfile.TemporaryDirectory() as d,
            patch.object(Path, "home", return_value=Path(d)),
            patch("xsquare_data.desktop.teach.factory") as factory,
        ):
            factory.return_value = dict(state="busy")
            with self.assertRaises(ValueError):
                change(*args)
            rec.begin.assert_not_called()
            self.assertFalse(session.checking)
            self.assertFalse(session.ticket)
            factory.side_effect = [dict(state="idle"), dict(state="ready", gravity=[True, True], followers=True)]
            change(*args)
            rec.begin.assert_called_once_with("demo")
            session.active = True
            with self.assertRaises(ValueError):
                change(*args)
            self.assertEqual(factory.call_count, 3)
            rec.capture_lock.close()


class AutomaticControl(unittest.TestCase):
    def setUp(self):
        from xsquare_data.recording import recorder
        from xsquare_data.recording.ownership import claim
        self.claim = claim
        self.rec = recorder
        self.root = tempfile.TemporaryDirectory()
        self.addCleanup(self.root.cleanup)
        home = patch.object(Path, "home", return_value=Path(self.root.name))
        home.start()
        self.addCleanup(home.stop)
        self.m = Obj(active=False, checking=False, ticket="")
        self.ready = dict(state="ready", gravity=[True, True], followers=True)
        ctx = patch.multiple(
            recorder, db=None, running=True, capture_lock=None, pending=set(),
            root=Path(self.root.name).resolve(), stopping=threading.Event(),
            profile="desktop", capture_task="grip", teaching_owned=False, reference={}, result={}, batch="", checks=lambda: [],
            free=lambda: 10, enqueue=Mock(), FFMPEG=sys.executable, failures={}, teaching_stage="",
        )
        ctx.start()
        self.addCleanup(ctx.stop)
        ctx = patch.object(recorder, "storage_check")
        ctx.start()
        self.addCleanup(ctx.stop)
        self.addCleanup(self.cleanup)

    def cleanup(self):
        if self.rec.db:
            self.rec.db.close()
        self.rec.release_capture()

    def start(self):
        return change(self.rec, self.m, dict(hostname=socket.gethostname()), "fake",
                      dict(cmd="teach_record", confirmed=True, task="grip"))

    def end(self):
        return change(self.rec, self.m, dict(hostname=socket.gethostname()), "fake",
                      dict(cmd="teach_end", confirmed=True, task="grip"))

    def test_home_only(self):
        def home():
            return change(self.rec, self.m, dict(hostname=socket.gethostname()), "fake",
                          dict(cmd="teach_home", confirmed=True, task="grip"))
        idle = dict(state="idle", gravity=[False, False])
        with patch("xsquare_data.desktop.teach.factory",
                   side_effect=[idle, self.ready, self.ready, dict(idle, homed=True), self.ready]) as f:
            with patch.object(self.rec, "begin") as begin:
                for _ in range(2):
                    self.assertTrue(home()["teaching"])
                    self.assertEqual(self.rec.capture_task, "grip")
                    self.assertIsNone(self.rec.db)
                    self.assertIsNone(self.rec.capture_lock)
                begin.assert_not_called()
            with patch.object(self.rec, "db", True), self.assertRaises(ValueError):
                home()
            self.assertEqual([x.args[1] for x in f.call_args_list],
                             ["status", "start", "status", "stop", "resume"])

    def test_task_then_two_homing_cycles_and_end(self):
        self.rec.capture_task = ""
        status = lambda: self.rec.request(dict(cmd="status"))
        idle = dict(state="idle", gravity=[False, False])
        with patch("xsquare_data.desktop.teach.factory",
                   side_effect=[idle, self.ready, self.ready, dict(idle, homed=True), self.ready, idle]) as f:
            with self.assertRaisesRegex(ValueError, "先开始"):
                self.start()
            self.rec.request(dict(cmd="start_task", task="grip"))
            self.assertEqual(status()["capture_task"], "grip")
            with self.assertRaises(ValueError):
                self.rec.request(dict(cmd="start_task", task="other"))
            f.assert_not_called()
            self.start()
            with self.assertRaises(ValueError):
                self.end()
            self.rec.request(dict(cmd="discard", episode=self.rec.folder.name))
            self.assertEqual(status()["capture_task"], "grip")
            self.start()
            self.rec.request(dict(cmd="save", episode=self.rec.folder.name))
            self.end()
            self.assertEqual(status()["capture_task"], "")
            self.assertEqual([c.args[1] for c in f.call_args_list],
                             ["status", "start", "status", "stop", "resume", "stop"])

    def test_task_without_take_does_not_change_hardware(self):
        with patch("xsquare_data.desktop.teach.factory") as f:
            self.end()
            self.assertFalse(self.rec.capture_task)
            f.assert_not_called()

    def test_no_resume_after_unconfirmed_homing(self):
        self.rec.teaching_owned = True
        with patch("xsquare_data.desktop.teach.factory",
                   side_effect=[self.ready, dict(state="idle", homed=False)]) as f:
            with self.assertRaisesRegex(ValueError, "未确认本轮"):
                self.start()
            self.assertEqual(f.call_count, 2)
            self.assertIsNone(self.rec.db)

    def test_rehome_requires_confirmed_idle(self):
        self.rec.teaching_owned = True
        with patch("xsquare_data.desktop.teach.factory",
                   side_effect=[self.ready, self.ready]) as f:
            with self.assertRaisesRegex(ValueError, "未结束"):
                self.start()
            self.assertIsNone(self.rec.db)
            self.assertIsNone(self.rec.capture_lock)
            self.assertEqual([c.args[1] for c in f.call_args_list], ["status", "stop"])

    def test_acquire_before_factory_and_release_at_end(self):
        stages = []
        def factory(container, action):
            with self.assertRaisesRegex(ValueError, "占用"):
                self.claim()
            self.assertIsNone(self.rec.db)
            stages.append((action, self.rec.teaching_stage))
            return dict(state="idle") if action == "status" else self.ready
        with patch("xsquare_data.desktop.teach.factory", side_effect=factory):
            self.start()
            with self.assertRaises(ValueError):
                self.claim()
            self.rec.discard(self.rec.folder.name)
            self.assertIsNone(self.rec.capture_lock)
            self.start()
            self.rec.finish("no samples")
            self.assertIsNone(self.rec.capture_lock)
        self.assertEqual([x[0] for x in stages], ["status","start"] * 2)
        self.assertIn("接管", stages[0][1])
        self.assertIn("回零", stages[1][1])
        self.claim().close()

    def test_busy_or_failed_no_recording(self):
        with patch("xsquare_data.desktop.teach.factory") as factory:
            with self.claim():
                with self.assertRaises(ValueError):
                    self.start()
                factory.assert_not_called()
            for state in [dict(state="busy", sdk=1), self.ready | dict(followers=False)]:
                factory.return_value = state
                with self.assertRaises(ValueError):
                    self.start()
                self.assertIsNone(self.rec.db)
                self.assertFalse(self.m.checking)
                self.claim().close()

    def test_wait_only_for_our_replay(self):
        import time
        self.m.released_at = time.monotonic()
        with patch("xsquare_data.desktop.teach.factory",
                   side_effect=[dict(state="busy", sdk=1), dict(state="idle"), self.ready]) as f:
            self.start()
            self.assertEqual([x.args[1] for x in f.call_args_list], ["status","status","start"])
        self.rec.discard(self.rec.folder.name)

class FactoryHome(unittest.TestCase):
    def call_home(self, success=True, observed=True):
        from xsquare_data.ros import desktop_teach as t
        self.home, self.at = Mock(), Mock()
        self.home.call_async.return_value.result.return_value = Obj(res=success,error_code=7,message="busy")
        self.at.call_async.return_value.result.return_value.res = True
        node = Mock()
        node.create_client.return_value = self.at
        idle = dict(task=[0,1,0], sdk=2, mode=1, ready=True, hardware=True,
                    safety=True, emergency=False, fault=0, planner=3)
        samples = iter([idle,dict(idle,task=[6,3,0],mode=9)] if observed else [idle])
        enums=Obj(EnumTaskType=Obj(TASK_TYPE_HOMING=6),EnumTaskOptType=Obj(TASK_OPERATION_TYPE_START=1))
        with patch.dict(sys.modules, {"rclpy":Mock(),"protocol.srv":Mock(),"protocol.msg":enums}), patch.object(t,"time",Mock(monotonic=Mock(side_effect=range(100)))):
            return t.home_once(node,lambda:next(samples,idle),self.home)

    def test_once_and_readback(self):
        self.assertTrue(self.call_home()["homed"])
        self.home.call_async.assert_called_once()
        req=self.home.call_async.call_args.args[0]
        self.assertEqual((req.task_type,req.operation_type,req.task_operation_request.need_homing),(6,1,False))
        self.at.call_async.assert_called_once()

    def test_no_retry_or_stale_idle(self):
        for result,observed in [(False,True),(True,False)]:
            with self.assertRaises(ValueError):
                self.call_home(result,observed)
            self.home.call_async.assert_called_once()
            self.at.call_async.assert_not_called()
