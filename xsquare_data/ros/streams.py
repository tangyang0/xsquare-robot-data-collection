"""Run inside the robot ROS environment. No publishers or motion clients."""

import select, threading
import os, sys, struct, time, math
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState, CompressedImage
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, WrenchStamped
from topics import topics

classes = {
    t.__name__: t
    for t in (JointState, CompressedImage, Odometry, PoseStamped, WrenchStamped)
}
out = sys.stdout.buffer


def lease():
    while select.select([0], [], [], 5)[0] and os.read(0, 64):
        pass
    os._exit(0)


threading.Thread(target=lease, daemon=True).start()
rclpy.init()
node = rclpy.create_node(
    "quanta_capture_reader", enable_rosout=False, start_parameter_services=False
)


def callback(i, typ, name):
    def read(raw):
        now = time.time_ns()
        sec, ns = struct.unpack_from("<iI", raw, 4)
        stamp = sec * 1000000000 + ns
        extra = b""
        if name in ("master_left_gripper", "master_right_gripper"):
            msg = deserialize_message(raw, typ)
            msg.velocity = []
            msg.effort = []
            raw = serialize_message(msg)
        if name in (
            "head_joint_states",
            "lift_joint_states",
            "odometry",
            "left_arm",
            "right_arm",
            "left_gripper",
            "right_gripper",
            "master_left_arm",
            "master_right_arm",
        ):
            msg = deserialize_message(raw, typ)
            if name == "odometry":
                p = msg.pose.pose
                q = p.orientation
                values = [
                    p.position.x,
                    p.position.y,
                    math.atan2(
                        2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                    ),
                ]
            else:
                values = msg.position
            extra = struct.pack("<" + "d" * len(values), *values)
        out.write(
            struct.pack("<BQQII", i, stamp, now, len(extra), len(raw)) + extra + raw
        )

    return read


for i, (name, path, kind) in enumerate(topics):
    typ = classes[kind]
    node.create_subscription(
        typ,
        path,
        callback(i, typ, name),
        QoSProfile(depth=20 if kind == "CompressedImage" else 32,
                   reliability=ReliabilityPolicy.BEST_EFFORT),
        raw=True,
    )
try:
    rclpy.spin(node)
except BrokenPipeError:
    os._exit(0)
