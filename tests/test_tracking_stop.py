"""Virtual desktop signals only. No robot or transport is opened."""
import time
import unittest
from unittest.mock import Mock, patch
from tests.test_desktop_motion import config
from xsquare_data.desktop.motion import DesktopIO, hardware
from xsquare_data.desktop import source_replay as sr
from xsquare_data.playback.motion_replay import Plan, TRACKING_RAD, TrackingDeviation


class StopTests(unittest.TestCase):
    def setUp(self):
        io = self.io = DesktopIO(None, lambda: True)
        io.cfg = config()
        io.hardware = hardware(io.cfg)
        io.ready = Mock()
        io.program = None
        io.abort = Mock()
        io.write = Mock()
        self.goal = (0.,)*13 + (.35,)
        self.plan = io.approved_source = Plan((self.goal,)*2, {}, (), (0, 33333333))
        io.four = Mock(prev=self.goal)
        self.error = TRACKING_RAD + .002
        self.mode = "stable"
        io.channels = {}
        for side in ("left", "right"):
            for part in ("arm", "gripper"):
                channel = side+"_"+part
                names = io.cfg["arms"][side]["joint_names"] if part=="arm" else [side+"_arm_gripper"]
                def read(wait=0, key=channel, names=names):
                    pos = [0.]*len(names)
                    vel = pos.copy()
                    if key=="right_gripper":
                        n = io.channels[key].read.call_count
                        diff = self.error if n <= 2 else 0.
                        if self.mode=="stuck":
                            diff = self.error
                        if self.mode=="diverging" and n>1:
                            diff = self.error+.01
                        if self.mode=="moving":
                            vel[0] = .08
                        if self.mode=="invalid":
                            vel = []
                        pos[0] = self.goal[-1]-diff
                    return dict(stamp=time.time()-.002, names=names, positions=pos, velocities=vel)
                io.channels[channel] = Mock(read=Mock(side_effect=read))

    def tearDown(self):
        self.io.write.assert_not_called()
        self.io.four.send.assert_not_called()

    def test_transient_then_verified_rest(self):
        with self.assertRaises(sr.ReplayStopped):
            sr.execute(self.plan,self.io)
        self.io.abort.assert_not_called()

    def test_approach(self):
        self.io.program = Plan((self.goal,)*2,{},())
        with self.assertRaises(sr.ReplayStopped):
            sr.execute(self.plan,self.io)
        self.io.abort.assert_not_called()

    def test_unconfirmed(self):
        for mode in ("stuck","diverging","moving","invalid"):
            with self.subTest(mode=mode):
                self.mode=mode
                self.io.abort.reset_mock()
                self.io.channels["right_gripper"].read.reset_mock()
                with self.assertRaises(ValueError):
                    sr.execute(self.plan,self.io)
                self.io.abort.assert_called_once()

    def test_unknown_publication(self):
        with patch.object(sr,"play",side_effect=TimeoutError), patch.object(sr,"confirm_rest") as rest:
            with self.assertRaises(TimeoutError):
                sr.execute(self.plan,self.io)
            rest.assert_not_called()
            self.io.abort.assert_called_once()
