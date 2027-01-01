"""Subscription-only desktop ROS reader; source runs in the tools container."""

import json, math, os, select, struct, sys, threading, time
from functools import lru_cache


def joint_index(msg):
    index = {key: i for i, key in enumerate(msg.name)}
    if len(index) != len(msg.name) or len(msg.position) != len(msg.name):
        raise ValueError("Invalid joint feedback")
    return index


def split_joint(msg, names, index=None, *, key=None):
    if index is None:
        index = joint_index(msg)
    ids = [index[key] for key in names]
    fields = []
    # JointState requires all three arrays. Empty means unavailable, not zero.
    arrays = (msg.position, msg.velocity, msg.effort)
    if key in ("master_left_gripper", "master_right_gripper"):
        arrays = (msg.position, (), ())
    for a in arrays:
        if a and len(a) != len(msg.name):
            raise ValueError("Partial joint array")
        values = [a[i] for i in ids] if a else []
        if not all(map(math.isfinite, values)):
            raise ValueError("Non-finite joint feedback")
        fields.append(values)
    return fields


@lru_cache(maxsize=128)
def joint_layout(frame, names, sizes):
    """Static little-endian JointState CDR layout, aligned after encapsulation."""
    raw = bytearray(b"\0\1\0\0" + bytes(8))

    def align(n):
        raw.extend(bytes((4 - len(raw)) % n))

    def size(n):
        align(4)
        raw.extend(struct.pack("<I", n))

    def string(value):
        text = value.encode("utf-8") + b"\0"
        size(len(text))
        raw.extend(text)

    string(frame)
    size(len(names))
    for name in names:
        string(name)
    slots = []
    for n in sizes:
        size(n)
        if n:
            align(8)
            slots.append((len(raw), struct.Struct(f"<{n}d")))
            raw.extend(bytes(8 * n))
    return bytes(raw), slots


def joint_packet(header, names, fields):
    template, slots = joint_layout(header.frame_id, tuple(names), tuple(map(len, fields)))
    raw = bytearray(template)
    struct.pack_into("<iI", raw, 4, header.stamp.sec, header.stamp.nanosec)
    for (offset, fmt), values in zip(slots, filter(len, fields)):
        fmt.pack_into(raw, offset, *values)
    return raw


def main():
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState, CompressedImage
    from geometry_msgs.msg import PoseStamped

    def lease():
        while select.select([0], [], [], 5)[0] and os.read(0, 64):
            pass
        os._exit(0)

    threading.Thread(target=lease, daemon=True).start()
    cfg = json.loads(sys.argv[1])
    rclpy.init()
    node = rclpy.create_node(
        "xsquare_desktop_recorder", enable_rosout=False, start_parameter_services=False
    )
    groups = {}
    for i, (key, path, kind) in enumerate(cfg["streams"]):
        groups.setdefault((path, kind), []).append((i, key))
    classes = {c.__name__: c for c in (JointState, CompressedImage, PoseStamped)}

    def callback(kind, channels):
        def receive(msg):
            now = time.time_ns()
            t = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if not -0.1e9 <= now - t <= 1e9:
                return
            if kind == "JointState":
                try:
                    index = joint_index(msg)
                except ValueError:
                    return
            packets = []
            for i, key in channels:
                if kind == "JointState":
                    names = cfg["names"][key]
                    try:
                        fields = split_joint(msg, names, index, key=key)
                    except (ValueError, IndexError, KeyError):
                        continue
                    b = joint_packet(msg.header, names, fields)
                else:
                    if kind == "CompressedImage":
                        image = bytes(msg.data)
                        if not image.startswith(b"\xff\xd8") or image.rfind(b"\xff\xd9") < 2:
                            continue
                    b = serialize_message(msg)
                packets.append(struct.pack("<BQQII", i, t, now, 0, len(b)) + b)
            # One write for every joint group sharing this source timestamp.
            if packets:
                sys.stdout.buffer.write(b"".join(packets))

        return receive

    # At 200 Hz the default depth of five loses samples during a 30 ms
    # scheduling delay. Buffer small feedback messages only, never video.
    feedback = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
    for (path, kind), channels in groups.items():
        node.create_subscription(
            classes[kind], path, callback(kind, channels),
            qos_profile_sensor_data if kind == "CompressedImage" else feedback,
        )
    try:
        rclpy.spin(node)
    except BrokenPipeError:
        os._exit(0)


if __name__ == "__main__":
    main()
