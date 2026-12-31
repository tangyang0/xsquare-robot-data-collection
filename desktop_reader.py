"""Subscription-only desktop ROS reader; source runs in the tools container."""

import json, math, os, select, struct, sys, threading, time


def split_joint(msg, names):
    if len(set(msg.name)) != len(msg.name) or len(msg.position) != len(msg.name):
        raise ValueError("Invalid joint feedback")
    index = {key: i for i, key in enumerate(msg.name)}
    ids = [index[key] for key in names]
    fields = []
    for a in (msg.position, msg.velocity, msg.effort):
        if a and len(a) != len(msg.name):
            raise ValueError("Partial joint array")
        values = [a[i] for i in ids] if a else []
        if not all(map(math.isfinite, values)):
            raise ValueError("Non-finite joint feedback")
        fields.append(values)
    return fields


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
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
            for i, key in channels:
                out = msg
                if kind == "JointState":
                    names = cfg["names"][key]
                    try:
                        pos, vel, eff = split_joint(msg, names)
                    except (ValueError, IndexError, KeyError):
                        continue
                    out = JointState(
                        header=msg.header,
                        name=names,
                        position=pos,
                        velocity=vel,
                        effort=eff,
                    )
                elif kind == "CompressedImage":
                    image = bytes(msg.data)
                    if (
                        not image.startswith(b"\xff\xd8")
                        or image.rfind(b"\xff\xd9") < 2
                    ):
                        continue
                b = serialize_message(out)
                sys.stdout.buffer.write(struct.pack("<BQQII", i, t, now, 0, len(b)) + b)

        return receive

    for (path, kind), channels in groups.items():
        node.create_subscription(
            classes[kind], path, callback(kind, channels), qos_profile_sensor_data
        )
    try:
        rclpy.spin(node)
    except BrokenPipeError:
        os._exit(0)


if __name__ == "__main__":
    main()
