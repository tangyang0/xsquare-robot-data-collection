"""Independent mock-only cancellation owner for an action client process."""

import os
import subprocess
import sys
import time
import uuid

import rclpy
from action_msgs.srv import CancelGoal
from unique_identifier_msgs.msg import UUID


def make_cancel_client(node):
    if (
        node.get_namespace() != "/clock_lab_mock"
        or os.environ.get("ROS_DOMAIN_ID") != "181"
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
    ):
        raise RuntimeError("Requires an isolated mock")
    client = node.create_client(
        CancelGoal, "sim_arms/follow_joint_trajectory/_action/cancel_goal"
    )
    if not client.wait_for_service(timeout_sec=4):
        raise TimeoutError("Cannot supervise mock action cancellation")
    return client


def cancel_one(node, client, key):
    token = uuid.UUID(hex=key)
    if token.int == 0:
        raise ValueError("Never issue a blanket cancellation")
    req = CancelGoal.Request()
    req.goal_info.goal_id = UUID(uuid=list(token.bytes))
    f = client.call_async(req)
    rclpy.spin_until_future_complete(node, f, timeout_sec=1.0)
    if not f.done() or not any(
        bytes(g.goal_id.uuid) == token.bytes for g in f.result().goals_canceling
    ):
        raise RuntimeError("Mock guardian could not confirm cancellation of this goal")
    print("GUARD accepted cancellation", flush=True)


if __name__ == "__main__":
    rclpy.init(args=[])
    n = rclpy.create_node("mock_action_guardian", namespace="/clock_lab_mock")
    key = uuid.uuid4().hex
    try:
        client = make_cancel_client(n)
        with subprocess.Popen(
            [sys.executable, "action_lab.py"], env={**os.environ, "MOCK_ACTION_ID": key}
        ) as child:
            until = time.monotonic() + 75
            try:
                while child.poll() is None and time.monotonic() < until:
                    rclpy.spin_once(n, timeout_sec=0.01)
                if child.poll() != 0:
                    raise RuntimeError("Mock action worker lost or stalled")
            except BaseException:
                if child.poll() is None:
                    child.kill()
                    child.wait(timeout=1)
                cancel_one(n, client, key)
                raise
    finally:
        n.destroy_node()
        rclpy.shutdown()
