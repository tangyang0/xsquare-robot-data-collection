"""Private, networkless copy of the vendor dispatcher. No live ROS endpoints."""
import json
import os
import select
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

BIN = "/opt/xr/bot/x2robot_action_dispatcher_cpp/lib/x2robot_action_dispatcher_cpp/x2robot_action_dispatcher_cpp"


def main():
    rows = json.loads(sys.stdin.readline())
    rclpy.init()
    node = rclpy.create_node("replay_private")
    pubs = [node.create_publisher(JointTrajectory, "/x2robot/action_chunk/arm" + i, 1)
            for i in ("1", "2")]
    counts = [0]*4
    frames = {}
    emitted = 0

    def receive(channel, values):
        nonlocal emitted
        k = counts[channel]
        counts[channel] += 1
        frame = frames.setdefault(k, {})
        frame[channel] = values
        if len(frame) == 4:
            if k != emitted:
                raise RuntimeError("分发器输出不同步")
            print(json.dumps([k, time.monotonic_ns(), frame[0]+frame[1]+frame[2]+frame[3]],
                             allow_nan=False), flush=True)
            del frames[k]
            emitted += 1

    def pose(i, msg):
        p, q = msg.pose.position, msg.pose.orientation
        receive(i, [p.x,p.y,p.z,q.x,q.y,q.z,q.w])

    subs = []
    chunks = []
    for i, side in enumerate(("left", "right")):
        subs.append(node.create_subscription(PoseStamped, f"/{side}_arm_cartesian_controller/pose_cmd",
                                             lambda msg, j=i*2: pose(j, msg), 10))
        subs.append(node.create_subscription(Float64MultiArray, f"/{side}_gripper_controller/commands",
                                             lambda msg, j=i*2+1: receive(j, list(msg.data)), 10))
        chunk = JointTrajectory()
        chunk.header.frame_id = f"arm{i+1}"
        chunk.joint_names = "x y z qx qy qz qw gripper".split()
        for offset, values in rows:
            point = JointTrajectoryPoint(positions=values[8*i:8*i+8])
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(offset, 10**9)
            chunk.points.append(point)
        chunks.append(chunk)
    until = time.monotonic() + float(os.environ["READY_SECONDS"])
    while not (all(p.get_subscription_count() for p in pubs)
               and all(s.get_publisher_count() for s in subs)):
        if time.monotonic() > until:
            raise TimeoutError("原厂分发器未连接")
        rclpy.spin_once(node, timeout_sec=.02)
    print("ready", flush=True)
    if sys.stdin.readline() != "go\n":
        return
    stamp = node.get_clock().now().to_msg()
    for p, chunk in zip(pubs, chunks):
        chunk.header.stamp = stamp
        p.publish(chunk)
    until = time.monotonic() + rows[-1][0]/1e9 + float(os.environ["READY_SECONDS"])
    while emitted < len(rows):
        if select.select([sys.stdin], [], [], 0)[0]:
            return
        if time.monotonic() > until:
            raise TimeoutError("分发器输出未完成")
        rclpy.spin_once(node, timeout_sec=.02)


if __name__ == "__main__":
    with subprocess.Popen([BIN, "--ros-args", "-p", "control_dt:=" + str(1/30),
                           "-p", "enable_align_blend:=false", "-p", "dispatcher_cpu:=-1",
                           "-p", "realtime_priority:=0"], stdout=subprocess.DEVNULL,
                          stdin=subprocess.DEVNULL) as child:
        try:
            main()
        finally:
            child.terminate()
