import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from xsquare_data.desktop.four_stream import FourStream, worker_code
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.ros.desktop_four import NAMES, check_state, split


class StreamTests(unittest.TestCase):
    def test_sources_and_order(self):
        source = worker_code()
        compile(source, "<four>", "exec")
        self.assertNotIn("TaskOperation", source)
        self.assertNotIn("create_client(", source)
        q = [i * 0.01 for i in range(14)]
        self.assertEqual(split(q), (q[:6], q[6:7], q[7:13], q[13:]))
        for bad in (q[:13], [float("nan")] * 14, q[:13] + [1.6]):
            with self.assertRaises(ValueError):
                split(bad)

    def test_owner_loss(self):
        state = {
            "sdk": 1,
            "task": [5, 3, 0],
            "mode": 4,
            "ready": True,
            "planner": 1,
            "emergency": False,
            "fault": 0,
            "safety": True,
            "hardware": True,
            "gravity": [False, False],
            "followers": False,
            "controllers": NAMES,
        }
        check_state(state)
        for key, value in (
            ("task", [15, 3, 0]),
            ("task", [3, 3, 0]),
            ("mode", 13),
            ("sdk", 2),
            ("controllers", NAMES[:-1]),
            ("emergency", True),
            ("safety", False),
            ("gravity", [True, True]),
            ("fault", 1),
        ):
            with self.assertRaises(RuntimeError):
                check_state(dict(state, **{key: value}))

    def test_segment_and_stop(self):
        stream = FourStream.__new__(FourStream)
        stream.send = Mock()
        stream.prev = None
        stream.next_time = 0
        io = SimpleNamespace(read=lambda: (0.0,) * 14, check=Mock(), ages=[0.0] * 14)
        stream.segment((0.0,) * 14, io)
        stream.segment((0.01,) * 14, io)
        self.assertEqual(stream.send.call_count, 11)
        self.assertEqual(stream.prev, (0.01,) * 14)
        io.read = lambda: (0.0,) * 7 + (0.01 + LIMITS.tracking.moving_rad + .001,) + (0.0,) * 6
        with self.assertRaisesRegex(ValueError, "右臂 J1"):
            stream.segment((0.01,) * 14, io)
        self.assertEqual(stream.send.call_count, 11)
        io.check.side_effect = ValueError("stop")
        with self.assertRaisesRegex(ValueError, "stop"):
            stream.segment((0.01,) * 14, io)
        self.assertEqual(stream.send.call_count, 11)

    def test_transport_rejects_late_publication_once(self):
        from unittest.mock import patch
        stream = FourStream.__new__(FourStream)
        stream.seq = 0
        stream.p = Mock()
        stream.expect = Mock(return_value=200)
        with patch("xsquare_data.desktop.four_stream.time.monotonic_ns",
                   side_effect=[100,110,205]), patch("os.write",side_effect=lambda _,data:len(data)) as send:
            with self.assertRaisesRegex(TimeoutError, "发布超时"):
                stream.send((0.,)*14,Mock(),expires=200)
            send.assert_called_once()

    def test_read_guards_last_goal_even_when_next_goal_is_closer(self):
        from xsquare_data.desktop.motion import DesktopIO
        from tests.test_desktop_motion import config
        import time
        io = DesktopIO(None, lambda: True)
        io.cfg = config()
        io.hardware = io.cfg
        io.four = SimpleNamespace(prev=(0.,)*14)
        io.channels = {}
        for side in ("left", "right"):
            for part in ("arm", "gripper"):
                names = io.cfg["arms"][side]["joint_names"] if part=="arm" else [side+"_arm_gripper"]
                positions = [0.]*len(names)
                if side=="right" and part=="arm":
                    positions[2] = -(LIMITS.tracking.moving_rad + 0.01)
                ch = Mock()
                ch.read.return_value = dict(names=names,positions=positions,stamp=time.time())
                io.channels[side+"_"+part] = ch
        with self.assertRaisesRegex(ValueError,"右臂 J3"):
            io.read()
