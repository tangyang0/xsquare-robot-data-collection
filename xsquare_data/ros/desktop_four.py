"""Container-side desktop transport, no queued trajectory or mode changes.

Only activated after the parent has the SDK session, arm lock and audited plan.
One pending sample at most. stdin EOF never triggers another target.
"""

import json
import math
import sys
import threading
import time

NAMES = (
    "left_arm_joint_controller",
    "left_gripper_controller",
    "right_arm_joint_controller",
    "right_gripper_controller",
)


POSE_NAMES = tuple(name.replace("_arm_joint_", "_arm_cartesian_") for name in NAMES)


def check_state(state, *, pose=False):
    # Controller activity updates before the sampled factory mode. Never
    # latch the previous joint mode as the new Cartesian session identity.
    expected = 6 if pose else 4
    if state["mode"] != expected:
        raise RuntimeError(f"原厂控制模式未匹配，当前 {state['mode']}，需要 {expected}")
    if (
        state["sdk"] != 1
        or state["task"] != [5, 3, 0]
        or not state["ready"]
        or state["planner"] == 4
        or state["emergency"]
        or state["fault"]
        or not state["safety"]
        or not state["hardware"]
        or state["followers"] != pose
        or any(state["gravity"])
        or not set(POSE_NAMES if pose else NAMES).issubset(state["controllers"])
    ):
        raise RuntimeError("原厂 SDK 控制未就绪或已退出，停止发送")


def pose_messages(values, stamp):
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Float64MultiArray
    if len(values) != 16 or not all(map(math.isfinite, values)):
        raise ValueError("末端四路数据无效")
    out = []
    for i in (0, 8):
        msg = PoseStamped()
        msg.header.stamp = stamp
        pos, quat = msg.pose.position, msg.pose.orientation
        pos.x, pos.y, pos.z = values[i:i+3]
        quat.x, quat.y, quat.z, quat.w = values[i+3:i+7]
        out.extend([msg, Float64MultiArray(data=[values[i+7]])])
    return out


def dispatch_pose(node, sample, running, rclpy):
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Float64MultiArray
    until = time.monotonic() + DISCOVERY_MS / 1000
    publishers = []
    for name in POSE_NAMES:
        arm = "_arm_" in name
        publishers.append(node.create_publisher(
            PoseStamped if arm else Float64MultiArray,
            "/" + name + ("/pose_cmd" if arm else "/commands"), 1))
    while True:
        try:
            state = sample()
            check_state(state, pose=True)
            if all(any(s.node_name == key and s.node_namespace == "/"
                       for s in node.get_subscriptions_info_by_topic(pub.topic_name))
                   for key, pub in zip(POSE_NAMES, publishers)):
                break
        except (RuntimeError, ValueError):
            pass
        if time.monotonic() >= until:
            raise TimeoutError("原厂末端控制器未就绪")
        time.sleep(.025)
    print("pose_ready", flush=True)
    for seq, line in enumerate(sys.stdin, 1):
        index, expires, values = json.loads(line)
        messages = pose_messages(values, node.get_clock().now().to_msg())
        state = sample()
        check_state(state, pose=True)
        if (index != seq or not running.is_alive()
                or not rclpy.ok() or time.monotonic_ns() >= expires):
            raise RuntimeError("末端状态或帧序号异常，或目标过期，未发送")
        for pub, msg in zip(publishers, messages, strict=True):
            pub.publish(msg)
        print(index, time.monotonic_ns(), flush=True)


def split(values):
    if len(values) != 14 or not all(math.isfinite(x) for x in values):
        raise ValueError("四路数据无效")
    if not (0 <= values[6] <= 1.526 and 0 <= values[13] <= 1.526):
        raise ValueError("夹爪目标超出范围")
    return values[:6], values[6:7], values[7:13], values[13:]


def main():
    import rclpy
    from std_msgs.msg import Float64MultiArray

    rclpy.init(args=[])
    node = rclpy.create_node(
        "xsquare_desktop_replay", enable_rosout=False, start_parameter_services=False
    )
    # The parent bundles the same passive status reader used by teaching.
    sample = watch_desktop(node, max_age_s=STATUS_AGE_MS / 1000)  # noqa: F821
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    running = threading.Thread(target=executor.spin, daemon=True)
    running.start()
    try:
        if sys.stdin.readline() != "activate\n":
            return
        until = time.monotonic() + DISCOVERY_MS / 1000  # injected by worker_code()
        while True:
            try:
                check_state(sample())
                break
            except (ValueError, RuntimeError):
                if time.monotonic() >= until:
                    raise
                time.sleep(0.025)
        publishers = [
            node.create_publisher(Float64MultiArray, "/" + k + "/commands", 1)
            for k in NAMES
        ]
        for key, pub in zip(NAMES, publishers):
            while not any(
                s.node_name == key and s.node_namespace == "/"
                for s in node.get_subscriptions_info_by_topic(pub.topic_name)
            ):
                if time.monotonic() >= until:
                    raise TimeoutError("没有原厂订阅 " + key)
                time.sleep(0.02)
        check_state(sample())
        print("ready", flush=True)
        for seq, line in enumerate(sys.stdin, 1):
            if line == "activate_pose\n":
                for publisher in publishers:
                    node.destroy_publisher(publisher)
                return dispatch_pose(node, sample, running, rclpy)
            index, expires, values = json.loads(line)
            if seq != index:
                raise ValueError("四路帧序号错误")
            messages = [Float64MultiArray(data=list(chunk)) for chunk in split(values)]
            check_state(sample())
            if (
                not running.is_alive()
                or not rclpy.ok()
                or time.monotonic_ns() >= expires
            ):
                raise TimeoutError("四路目标过期，未下发")
            for pub, msg in zip(publishers, messages):
                pub.publish(msg)
            # Same Linux monotonic clock as the parent. This timestamps ROS
            # publish completion, not receipt by the physical controllers.
            print(index, time.monotonic_ns(), flush=True)
    except Exception as exc:
        # Report the cause before ROS teardown can consume the receipt window.
        print("ERROR " + str(exc), flush=True)
        raise SystemExit(1) from exc
    finally:
        executor.shutdown()
        running.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # noqa: BLE001 - report worker failure to the owner
        print("ERROR " + str(exc), flush=True)
        sys.exit(1)
