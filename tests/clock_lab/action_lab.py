"""Test the 24-axis action contract in an isolated controller manager, never the robot."""

import os
import struct
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from channels import MOCK_MASTERS, MOCK_NAMES, controller_columns
from control_msgs.action import FollowJointTrajectory
from impedance import mock_targets
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID

from xsquare_data.playback.trajectory_session import ReplayInterrupted, run_timed


def wait(future, timeout=2):
    end = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() >= end:
            raise TimeoutError("No action response")
        time.sleep(0.002)
    return future.result()


class LabAction:
    def __init__(self, node):
        self.node = node
        self.observed = []
        self.client = ActionClient(
            node, FollowJointTrajectory, "sim_arms/follow_joint_trajectory"
        )
        self.jaws = [
            node.create_publisher(Float64MultiArray, f"sim_{s}/commands", 1)
            for s in ("left", "right")
        ]
        self.feedback = node.create_subscription(
            JointState, "joint_states", self.record, qos_profile_sensor_data
        )
        self.indices = None
        self.cancelled = False
        self.reason = ""

    def record(self, msg):
        if set(msg.name) != set(MOCK_NAMES + MOCK_MASTERS):
            return
        if self.indices is None:
            self.indices = [msg.name.index(k) for k in MOCK_NAMES + MOCK_MASTERS]
            self.order = tuple(msg.name)
        if tuple(msg.name) != self.order:
            self.reason = "Joint order changed"
            return
        self.observed.append(
            (
                time.monotonic_ns(),
                msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                np.array([msg.position[i] for i in self.indices]),
            )
        )

    def send_pair(self, index):
        if self.result.done() and index < len(self.pairs) - 1:
            raise ReplayInterrupted("Action ended before final gripper target")
        for pub, msg in zip(self.jaws, self.pairs[index], strict=True):
            pub.publish(msg)

    def check(self):
        if self.reason:
            raise ReplayInterrupted(self.reason)
        now = time.monotonic_ns()
        if now - self.observed[-1][0] > 100_000_000:
            raise ReplayInterrupted("Mock feedback stale")
        if np.max(abs(self.observed[-1][2][14:] - self.master_start)) > 1e-8:
            raise ReplayInterrupted("Master drift")
        if (
            self.result.done()
            and self.result.result().status != GoalStatus.STATUS_SUCCEEDED
        ):
            raise ReplayInterrupted("Action not successful")
        if self.test == "cancel" and now >= self.start + 350_000_000:
            raise ReplayInterrupted("cancel")
        if self.test == "disconnect" and not self.lease.is_alive():
            raise ReplayInterrupted("disconnect")

    def cancel_and_confirm(self):
        if not self.result.done():
            reply = wait(self.handle.cancel_goal_async())
            if not any(
                bytes(x.goal_id.uuid) == bytes(self.handle.goal_id.uuid)
                for x in reply.goals_canceling
            ):
                raise RuntimeError("Mock cancellation unconfirmed")
        result = wait(self.result)
        if result.status != GoalStatus.STATUS_CANCELED:
            raise RuntimeError(f"Unexpected cancel status {result.status}")
        time.sleep(0.1)
        first = len(self.observed)
        time.sleep(0.16)
        rows = np.array([x[2] for x in self.observed[first:]])
        if (
            len(rows) < 10
            or not np.isfinite(rows).all()
            or np.max(np.ptp(rows, axis=0)) > 1.0e-6
        ):
            raise RuntimeError("Feedback did not confirm mock stop")
        self.cancelled = True

    def finished(self):
        return self.result.done()

    def confirm_endpoint(self):
        result = wait(self.result)
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code != 0
        ):
            raise RuntimeError("Action failed")
        time.sleep(0.1)
        self.check()
        np.testing.assert_allclose(
            self.observed[-1][2][:14], self.target[-1], atol=1.0e-5
        )

    def run(self, test):
        self.test = test
        if test == "full":
            rows = list(struct.iter_unpack("!QQ14d", Path("frames.bin").read_bytes()))
            ts = np.array([r[1] - rows[0][1] for r in rows])
            q = np.array([controller_columns(r[2:]) for r in rows])
            self.target = mock_targets(ts, q)
        else:
            ts = np.arange(480, dtype=np.int64) * 5_000_000
            ramp = np.interp(
                np.arange(len(ts)), [0, 20, 180, 320, 460, 479], [0, 0, 1, 1, 0, 0]
            )
            q = ramp[:, None] * np.linspace(0.02, 0.28, 14)
            self.target = q
        deadline = time.monotonic() + 6
        while (
            not self.observed
            or not self.client.server_is_ready()
            or any(p.get_subscription_count() != 1 for p in self.jaws)
        ):
            if time.monotonic() > deadline:
                raise RuntimeError("Expected only the isolated mock")
            time.sleep(0.01)
        self.master_start = self.observed[-1][2][14:]
        np.testing.assert_allclose(
            self.master_start, np.arange(1, 13) * 0.01, atol=1.0e-8
        )
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = MOCK_NAMES[:12]
        self.pairs = []
        for dt, row in zip(ts, self.target, strict=True):
            p = JointTrajectoryPoint(positions=row[:12].tolist())
            p.time_from_start.sec, p.time_from_start.nanosec = divmod(int(dt), 10**9)
            goal.trajectory.points.append(p)
            self.pairs.append(
                tuple(Float64MultiArray(data=[float(x)]) for x in row[12:])
            )
        self.start = time.monotonic_ns() + 1_000_000_000
        ros_start = self.node.get_clock().now().nanoseconds + (
            self.start - time.monotonic_ns()
        )
        goal.trajectory.header.stamp.sec, goal.trajectory.header.stamp.nanosec = divmod(
            ros_start, 10**9
        )
        self.handle = wait(
            self.client.send_goal_async(
                goal,
                goal_uuid=UUID(uuid=list(bytes.fromhex(os.environ["MOCK_ACTION_ID"]))),
            )
        )
        if not self.handle.accepted:
            raise RuntimeError("Goal rejected")
        self.result = self.handle.get_result_async()
        if test == "disconnect":
            self.lease = threading.Thread(
                target=time.sleep,
                args=(max(0, (self.start - time.monotonic_ns()) / 1e9 + 0.42),),
            )
            self.lease.start()
        print("START", test, len(ts), flush=True)
        try:
            timing = run_timed(self, ts, self.start, watchdog_ns=200_000_000)
        except ReplayInterrupted as exc:
            if test in ("cancel", "disconnect") and str(exc) == test and self.cancelled:
                print(
                    "CONFIRMED STOP",
                    test,
                    "master max drift",
                    np.max(
                        abs(
                            np.array([x[2][14:] for x in self.observed])
                            - self.master_start
                        )
                    ),
                    flush=True,
                )
                return
            raise
        if test in ("cancel", "disconnect"):
            raise RuntimeError("Cancel not exercised")
        snapshot = tuple(self.observed)
        t = np.array([x[1] for x in snapshot]) - ros_start
        actual = np.array([x[2] for x in snapshot])
        np.testing.assert_allclose(actual[:, 14:] - self.master_start, 0.0, atol=1.0e-8)
        if test == "smoke":
            np.testing.assert_allclose(
                actual[:, :14].max(axis=0), q.max(axis=0), atol=0.005
            )
        np.savez(
            "action.npz",
            ts=ts,
            q=q,
            targets=self.target,
            t=t,
            actual=actual[:, :14],
            masters=actual[:, 14:],
            names=MOCK_NAMES,
            sent=timing.offsets_ns,
            indices=timing.indices,
            mode="action",
        )
        print(
            "END",
            test,
            ts[-1] / 1e9,
            timing.offsets_ns[-1] / 1e9,
            len(timing.indices),
            "skipped",
            len(ts) - len(timing.indices),
            "master drift",
            np.max(np.ptp(actual[:, 14:], axis=0)),
            flush=True,
        )


if __name__ == "__main__":
    if (
        os.environ.get("ROS_DOMAIN_ID") != "181"
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
    ):
        raise RuntimeError("Requires isolated simulation")
    test = os.environ["CLOCK_LAB_CASE"]
    if test not in ("smoke", "cancel", "disconnect", "full"):
        raise ValueError(test)
    rclpy.init(args=[])
    node = rclpy.create_node("mock_action_client", namespace="/clock_lab_mock")
    trial = LabAction(node)
    th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    th.start()
    try:
        trial.run(test)
    finally:
        rclpy.shutdown()
        th.join(2)
        node.destroy_node()
