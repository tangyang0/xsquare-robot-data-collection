"""Observe the isolated mock after losing the ROS action client mid-trajectory."""

import os
import subprocess
import sys
import time
import uuid

import numpy as np
import rclpy
from channels import MOCK_MASTERS, MOCK_NAMES
from control_msgs.action import FollowJointTrajectory
from guard import cancel_one, make_cancel_client
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID

if (
    os.environ.get("ROS_DOMAIN_ID") != "181"
    or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
):
    raise RuntimeError("Isolated simulator required")
rclpy.init(args=[])
ns = "/clock_lab_mock"

if sys.argv[1:] == ["child"]:
    n = rclpy.create_node("mock_transient_client", namespace=ns)
    c = ActionClient(n, FollowJointTrajectory, "sim_arms/follow_joint_trajectory")
    if not c.wait_for_server(timeout_sec=4.0):
        raise TimeoutError("mock action unavailable")
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = MOCK_NAMES[:12]
    for i in range(3):
        p = JointTrajectoryPoint(positions=[0.0] * 11 + [i * 0.04])
        p.time_from_start.sec = i
        goal.trajectory.points.append(p)
    future = c.send_goal_async(
        goal, goal_uuid=UUID(uuid=list(bytes.fromhex(os.environ["MOCK_ACTION_ID"])))
    )
    rclpy.spin_until_future_complete(n, future, timeout_sec=2)
    if not future.result().accepted:
        raise RuntimeError("Goal refused")
    time.sleep(0.35)
    # This dedicated child owns no hardware. Simulate its unexpected exit.
    os._exit(73)

n = rclpy.create_node("mock_loss_observer", namespace=ns)
seen = []


def record(msg):
    if set(msg.name) == set(MOCK_NAMES + MOCK_MASTERS):
        seen.append((time.monotonic(), msg.position[msg.name.index(MOCK_NAMES[11])]))


sub = n.create_subscription(JointState, "joint_states", record, qos_profile_sensor_data)
try:
    deadline = time.monotonic() + 4
    while len(seen) < 5:
        if time.monotonic() > deadline:
            raise RuntimeError("Missing isolated feedback")
        rclpy.spin_once(n, timeout_sec=0.05)
    guarded = os.environ.get("CLOCK_LAB_CASE") == "guarded_loss"
    key = uuid.uuid4().hex
    if guarded:
        cancel = make_cancel_client(n)
    with subprocess.Popen(
        [sys.executable, __file__, "child"], env={**os.environ, "MOCK_ACTION_ID": key}
    ) as child:
        while child.poll() is None:
            rclpy.spin_once(n, timeout_sec=0.01)
        if child.returncode != 73:
            raise RuntimeError("Child simulation failed")
    exited = time.monotonic()
    if guarded:
        cancel_one(n, cancel, key)
    while time.monotonic() < exited + 2:
        rclpy.spin_once(n, timeout_sec=0.01)
    after = np.array([q for now, q in seen if now > exited + 0.05])
    if len(after) < 100 or not np.isfinite(after).all():
        raise RuntimeError("Missing mock feedback after client loss")
    if guarded and (np.ptp(after) > 1e-6 or not 0 < after[-1] < 0.075):
        raise RuntimeError("Failed to stop after mock worker loss")
    print(
        "END",
        os.environ["CLOCK_LAB_CASE"],
        "first_rad",
        after[0],
        "final_rad",
        after[-1],
        "movement_after_exit_rad",
        np.ptp(after),
        flush=True,
    )
finally:
    n.destroy_node()
    rclpy.shutdown()
