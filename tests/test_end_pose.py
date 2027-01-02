"""Synthetic poses, in-memory SDK and controller status only."""
import csv
import json
import tempfile
import time
import unittest
from xsquare_data.desktop.pose_dispatch import Dispatcher, rows
from pathlib import Path
from unittest.mock import Mock

from xsquare_data.desktop.end_pose import PoseSender, attach_poses
from xsquare_data.desktop.motion import recording_id
from xsquare_data.playback.motion_replay import Plan
from xsquare_data.ros.desktop_four import POSE_NAMES, check_state


class PoseTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name).resolve()
        (self.folder / "follower").mkdir()
        files = {}
        joint = (0.,)*6 + (0.2,) + (0.,)*6 + (0.4,)
        self.plan = Plan((joint, joint), {"hz": 30}, (), (0, 33333333))
        for side in ("left", "right"):
            name = f"follower/{side}_arm_pose.csv"
            files[side + "_arm_pose"] = dict(csv=name, topic=f"/{side}_arm/end_pose")
            for part in ("arm", "gripper"):
                (self.folder / "follower" / f"{side}_{part}.csv").touch()
            with (self.folder / name).open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow("frame source_ns frame_id quality x_m y_m z_m qx qy qz qw".split())
                for i, offset in enumerate(self.plan.offsets_ns):
                    w.writerow([i, 300 + offset, side + "_arm_neutral", "exact",
                                i/1000, 0, 0, 0, 0, 0, 1])
        (self.folder / "episode.json").write_text(json.dumps(dict(
            state="saved", profile="desktop", files=files, time_origin_ns=300,
            alignment=dict(hz=30, frames=2))))

    def test_wheeled_uses_same_pose_mapping(self):
        path = self.folder / "episode.json"
        data = json.loads(path.read_text())
        expected = attach_poses(self.folder, self.plan)
        data["profile"] = "wheeled"
        path.write_text(json.dumps(data))
        self.assertEqual(attach_poses(self.folder, self.plan, "wheeled"), expected)
        with self.assertRaises(ValueError):
            attach_poses(self.folder, self.plan)

    def test_data_and_mode(self):
        plan = attach_poses(self.folder, self.plan)
        self.assertEqual(plan.offsets_ns, self.plan.offsets_ns)
        self.assertFalse(self.plan.poses)
        io = Mock()
        io.sdk.message.side_effect = lambda name, **fields: fields
        sender = PoseSender(io, plan)
        io.sdk.call.assert_not_called()
        sender.activate()
        self.assertEqual(io.sdk.call.call_args.args[3]["mode"], "MANIPULATOR_END_POSE")
        io.four.activate_pose.assert_called_once()
        io.dispatcher.start.assert_called_once()
        for k,(dt, values) in enumerate(rows(plan)):
            self.assertEqual(dt,plan.offsets_ns[k])
            self.assertEqual(values[7::8], [0.2, 0.4])
            self.assertEqual(values[::8], [k/1000, k/1000])
            io.dispatcher.take.return_value = values
            deadline = time.monotonic_ns()+33333333
            sender.send(k, deadline)
            io.four.send.assert_called_with(values,io,expires=deadline)
        self.assertEqual(io.sdk.call.call_count,1)
        self.assertEqual(io.four.send.call_count,2)

    def test_bad_source_and_binding(self):
        before = recording_id(self.folder, pose=True)
        path = self.folder / "follower/left_arm_pose.csv"
        text = path.read_text()
        for a,b in (("exact","missing"),("left_arm_neutral","base_link"),
                    ("33333633","33333634"),("0,0,0,1","0,0,0,0")):
            path.write_text(text.replace(a,b))
            self.assertNotEqual(before, recording_id(self.folder, pose=True))
            with self.assertRaises(ValueError):
                attach_poses(self.folder, self.plan)

    def test_controller_identity(self):
        state = dict(sdk=1, task=[5,3,0], mode=6, ready=True, planner=1, emergency=False,
                     fault=0, safety=True, hardware=True, gravity=[False,False],
                     followers=True, controllers=POSE_NAMES)
        check_state(state, pose=True)
        with self.assertRaises(RuntimeError):
            check_state(state)
        for key, value in (("mode",4),("mode",1),("sdk",2), ("safety",False), ("emergency",True),
                           ("controllers",POSE_NAMES[:-1]),("followers",False)):
            with self.assertRaises(RuntimeError):
                check_state(dict(state, **{key:value}), pose=True)

    def test_dispatcher_stale_reordered_or_changed(self):
        d = Dispatcher.__new__(Dispatcher)
        d.rows = rows(attach_poses(self.folder, self.plan))
        target = d.rows[0][1]
        deadline = time.monotonic_ns()+33333333
        d.prefetch = [json.dumps([0, time.monotonic_ns(), target])]
        self.assertEqual(d.take(0,deadline),target)
        with self.assertRaises(TimeoutError):
            d.take(0,time.monotonic_ns()-1)
        for seq,values in [(1,target),(0,target[::-1])]:
            d.prefetch = [json.dumps([seq,time.monotonic_ns(),values])]
            with self.assertRaises(ValueError):
                d.take(0,deadline)

    def test_missing_frame_never_writes_second_frame(self):
        from xsquare_data.desktop.source_replay import NextTargetPending
        io = Mock()
        sender = PoseSender(io, attach_poses(self.folder, self.plan))
        io.dispatcher.take.side_effect = TimeoutError("ROS")
        with self.assertRaisesRegex(NextTargetPending, "第 2 帧未下发"):
            sender.send(1, time.monotonic_ns()+33000000)
        io.four.send.assert_not_called()
        io.sdk.call.assert_not_called()

    def test_pose_receipt_does_not_shift_next_deadline(self):
        from xsquare_data.desktop.source_replay import play
        from unittest.mock import patch
        plan = attach_poses(self.folder, self.plan)
        io = Mock()
        io.read.return_value = plan.points[0]
        sent = []
        now = [0]
        def send(index, expires):
            sent.append((index, expires))
            published = now[0]
            now[0] += 34_000_000 if not index else 0
            return published
        with patch("xsquare_data.desktop.end_pose.PoseSender") as sender:
            sender.return_value.send.side_effect = send
            play(plan, io, clock=lambda: now[0])
        self.assertEqual(sent, [(0,33333333),(1,66666666)])

    def test_pose_waits_for_factory_mode_even_with_cartesian_topics(self):
        import sys
        from io import StringIO
        from unittest.mock import patch
        from types import SimpleNamespace
        from xsquare_data.ros import desktop_four as worker
        node = Mock()
        node.get_subscriptions_info_by_topic.return_value = [
            SimpleNamespace(node_name=k,node_namespace="/") for k in POSE_NAMES]
        state = dict(sdk=1,task=[5,3,0],ready=True,planner=3,emergency=False,fault=0,
                     safety=True,hardware=True,gravity=[False,False],followers=True,controllers=POSE_NAMES)
        sample = Mock(side_effect=[dict(state,mode=k) for k in (4,4,6)])
        with patch.dict(sys.modules, {"geometry_msgs.msg":Mock(),"std_msgs.msg":Mock()}), \
             patch.object(worker,"DISCOVERY_MS",4000,create=True), \
             patch.object(sys,"stdin",StringIO("")),patch.object(sys,"stdout",StringIO()) as out:
            worker.dispatch_pose(node,sample,Mock(),Mock())
        self.assertEqual(sample.call_count,3)
        self.assertEqual(out.getvalue(),"pose_ready\n")
        node.create_publisher.return_value.publish.assert_not_called()
