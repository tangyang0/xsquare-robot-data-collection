"""Replay captured data on the isolated mock namespace only."""

import os
import struct
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from channels import MOCK_NAMES, controller_columns
from impedance import mock_targets
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

if (
    os.environ.get("ROS_DOMAIN_ID") != "181"
    or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
):
    raise RuntimeError("Requires simulation isolation")
records = list(struct.iter_unpack("!QQ14d", Path("frames.bin").read_bytes()))
assert all(x[0] == i for i, x in enumerate(records))
ts = np.array([x[1] - records[0][1] for x in records])
assert ts[-1] < 65_000_000_000 and np.all(np.diff(ts) > 0)
q = np.array([controller_columns(x[2:]) for x in records])
if not np.isfinite(q).all():
    raise ValueError("Non-finite source sample")
mode = os.environ.get("CLOCK_LAB_MODE", "forward")
targets = q if mode == "forward" else mock_targets(ts, q)
if os.environ.get("CLOCK_LAB_SMOKE") == "1":
    ts = np.arange(480, dtype=np.int64) * 5000000
    # Hold each distinct peak long enough for the controller input shaper to settle.
    ramp = np.interp(
        np.arange(len(ts)), [0, 40, 140, 300, 400, 479], [0, 0, 1, 1, 0, 0]
    )
    q = ramp[:, None] * np.linspace(0.02, 0.28, 14)
    targets = q
rclpy.init()
node = rclpy.create_node("mock_playback", namespace="/clock_lab_mock")
streams = [("sim_left", slice(12, 13)), ("sim_right", slice(13, 14))]
if mode == "topics":
    streams = [("sim_left_arm", slice(0, 6)), ("sim_right_arm", slice(6, 12))] + streams
    arms = None
else:
    arms = node.create_publisher(JointTrajectory, "sim_arms/joint_trajectory", 1)
pubs = [
    node.create_publisher(Float64MultiArray, name + "/commands", 1)
    for name, _ in streams
]
required = pubs if arms is None else [arms, *pubs]
names = MOCK_NAMES
observed = []


def record(msg):
    if set(msg.name) == set(names):
        observed.append(
            (
                msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                [msg.position[msg.name.index(k)] for k in names],
            )
        )


sub = node.create_subscription(
    JointState, "joint_states", record, qos_profile_sensor_data
)
thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
thread.start()
try:
    deadline = time.monotonic() + 5
    while not observed or any(not x.get_subscription_count() for x in required):
        if time.monotonic() > deadline:
            raise RuntimeError(
                (
                    node.get_topic_names_and_types(),
                    len(observed),
                    [x.get_subscription_count() for x in required],
                )
            )
        time.sleep(0.02)
    packets = [
        [Float64MultiArray(data=row[sl].tolist()) for _, sl in streams]
        for row in targets
    ]
    if arms is not None:
        path = JointTrajectory(joint_names=names[:12])
        for t, row in zip(ts, targets):
            p = JointTrajectoryPoint(positions=row[:12].tolist())
            p.time_from_start.sec, p.time_from_start.nanosec = divmod(int(t), 10**9)
            path.points.append(p)
    start = node.get_clock().now().nanoseconds + 1_000_000_000
    if arms is not None:
        path.header.stamp.sec, path.header.stamp.nanosec = divmod(start, 10**9)
        arms.publish(path)
    print("START", mode, len(ts), flush=True)
    sent = []
    # Fixed lab-only A/B test of transport alignment, never a motor calibration.
    lead_ns = 6_000_000 if mode == "forward" else 0
    if mode == "jaws" and os.environ.get("CLOCK_LAB_ALIGNMENT") == "1":
        lead_ns = 6_500_000
    for t, group in zip(ts, packets):
        due = start + int(t) - lead_ns
        while (left := due - node.get_clock().now().nanoseconds) > 0:
            time.sleep(left / 1e9)
        for pub, msg in zip(pubs, group):
            pub.publish(msg)
        sent.append(node.get_clock().now().nanoseconds - start)
    time.sleep(0.25)
finally:
    rclpy.shutdown()
    thread.join(2)
    node.destroy_node()
t = np.array([x[0] for x in observed]) - start
actual = np.array([x[1] for x in observed])
np.savez(
    "measured.npz",
    t=t,
    actual=actual,
    ts=ts,
    q=q,
    names=names,
    sent=sent,
    lead_ns=lead_ns,
    targets=targets,
    mode=mode,
)
print("END", len(t), sent[-1] / 1e9, np.max(abs(actual[-1] - targets[-1])), flush=True)
if os.environ.get("CLOCK_LAB_SMOKE") == "1":
    print("PEAKS", np.round(np.max(actual, axis=0), 4))
    np.testing.assert_allclose(
        np.max(actual, axis=0), np.max(targets, axis=0), atol=0.005
    )
