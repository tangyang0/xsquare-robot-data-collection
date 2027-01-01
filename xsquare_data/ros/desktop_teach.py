"""Persistent desktop factory task client. Run inside the tools container."""

import json
import time
import sys


def request_for(cls, action):
    if action not in ("start", "stop", "resume"):
        raise ValueError("未知示教操作")
    msg = cls.Request()
    msg.operation_type = 2 if action == "stop" else 1
    msg.task_type = 3
    detail = msg.task_operation_request
    detail.need_homing = action == "start"
    tele = detail.tele_operation_task_request
    tele.type = 2
    tele.tele_mode = 2
    tele.teleoperator_type = 1
    return msg


def classify(d):
    if d["emergency"] or d["fault"] or d["task"][2] or d["planner"] == 4:
        raise ValueError("急停、硬件或任务异常，禁止切换")
    if not d["hardware"] or not d["safety"]:
        raise ValueError("主从臂硬件或安全控制器未就绪")
    if d.get("sdk") in (1, 3):
        return "busy"
    if d["task"] == [0, 1, 0] and d["ready"]:
        if d["mode"] == 1:
            return "idle"
        # After SDK release the last joint (4) or Cartesian (6) mode can
        # persist. "followers" reports Cartesian controllers, not ownership.
        # Teleoperation, task and SDK status must independently be idle.
        if (
            d["mode"] in (4, 6)
            and d.get("sdk") == 2
            and d["planner"] in (1, 3)
            and d["tele"] == [0, 0]
            and d["gravity"] == [False, False]
            and d["followers"] == (d["mode"] == 6)
        ):
            return "idle"
    if d["task"] == [3, 3, 0] and d["tele"] == [2, 2]:
        if d["mode"] == 13 and d["ready"] and all(d["gravity"]) and d["followers"]:
            return "ready"
        return "teaching"
    return "busy"


def watch_desktop(node, max_age_s):
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from controller_manager_msgs.msg import ControllerManagerActivity
    from protocol.msg import (
        SdkStatus,
        TaskInfo,
        ModeControllerEnabledStatus,
        PowerEmergencyInfo,
        PowerFaultStatus,
    )

    latest = {}
    topics = {
        "sdk": ("/sdk/status", SdkStatus),
        "task": ("/application/task_info", TaskInfo),
        "mode": (
            "/realtime_controller_manager/mode_controller_enabled_status",
            ModeControllerEnabledStatus,
        ),
        "power": ("/hal/power/emergency_info", PowerEmergencyInfo),
        "fault": ("/hal/power/fault_status", PowerFaultStatus),
        "activity": ("/controller_manager/activity", ControllerManagerActivity),
    }
    for key, (topic, cls) in topics.items():
        qos = (
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            if key == "activity"
            else qos_profile_sensor_data
        )
        node.create_subscription(
            cls,
            topic,
            lambda msg, k=key: latest.update({k: (time.monotonic(), msg)}),
            qos,
        )

    def sample():
        now = time.monotonic()
        stale = [
            k
            for k in topics
            if k not in latest or (k != "activity" and now - latest[k][0] > max_age_s)
        ]
        if stale:
            raise ValueError("缺少最新反馈 " + ", ".join(stale))
        sdk, t, m, p, f, a = [latest[k][1] for k in topics]
        active = {c.name for c in a.controllers if c.state.label == "active"}
        hw = {c.name for c in a.hardware_components if c.state.label == "active"}
        sides = ("left", "right")
        return dict(
            controllers=sorted(active),
            sdk=sdk.status,
            task=[t.type, t.status, t.error_code],
            tele=[t.teleoperation_info.type, t.teleoperation_info.tele_mode],
            mode=m.mode,
            ready=m.ready,
            planner=m.motion_planner_status,
            emergency=p.emergency_stop,
            fault=f.fault_code,
            safety="safety_controller" in active,
            hardware=all(
                prefix + side + "_arm" in hw
                for prefix in ("master_", "")
                for side in sides
            ),
            gravity=[s + "_gravity_compensate_controller" in active for s in sides],
            followers=all(s + "_arm_cartesian_controller" in active for s in sides),
        )

    return sample


def main(action):
    import rclpy
    from protocol.srv import TaskOperation

    rclpy.init()
    node = rclpy.create_node(
        "xsquare_record_teach", enable_rosout=False, start_parameter_services=False
    )
    sample = watch_desktop(node, max_age_s=2.5)
    client = node.create_client(TaskOperation, "/application/request/task_operation")
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if client.service_is_ready():
            try:
                sample()
                break
            except ValueError:
                continue
    if action != "serve":
        print(json.dumps(operate(action, node, sample, client)))
        return
    import select

    # The private stdin pipe is the only command source. EOF releases the node.
    emit({"online": True})
    resume_until = 0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.025)
        if not select.select([sys.stdin], [], [], 0)[0]:
            continue
        line = sys.stdin.readline()
        if not line:
            return
        permit, resume_until = resume_until, 0
        try:
            cmd, expiry = json.loads(line)
            if time.monotonic() >= expiry:
                raise ValueError("示教请求已过期")
            if cmd == "resume" and time.monotonic() >= permit:
                raise ValueError("本轮回零未确认或已过期，请重新操作")
            reply = operate(cmd, node, sample, client)
            if cmd == "stop" and reply.get("homed"):
                resume_until = time.monotonic() + 1
            emit(reply)
        except Exception as e:
            emit({"error": str(e)})


def emit(data):
    print("TEACH " + json.dumps(data), flush=True)


def home_once(node, sample, home):
    import rclpy
    from protocol.srv import TaskOperation, RequestIsAtHome
    from protocol.msg import EnumTaskType, EnumTaskOptType

    # Application owns the entire motion. Never retry an ambiguous result.
    at = node.create_client(RequestIsAtHome, "/realtime_controller_manager/is_robot_at_home")
    try:
        if not home.wait_for_service(timeout_sec=1) or not at.wait_for_service(timeout_sec=1):
            raise ValueError("原厂回零服务未就绪")
        if classify(sample()) != "idle":
            raise ValueError("设备非空闲，未请求回零")
        request = TaskOperation.Request()
        request.task_type = EnumTaskType.TASK_TYPE_HOMING
        request.operation_type = EnumTaskOptType.TASK_OPERATION_TYPE_START
        # The task itself homes. Do not queue a second preparatory home.
        request.task_operation_request.need_homing = False
        pending = home.call_async(request)
        observed = False
        deadline = time.monotonic() + 40
        idle_since = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            d = sample()
            state = classify(d)
            if d["task"][0] not in (0, 6) or d["sdk"] in (1, 3):
                raise ValueError("回零期间控制任务已改变")
            if d["task"][0] == 6 or d["mode"] in (9, 11):
                observed = True
            if not pending.done():
                continue
            if not pending.result().res:
                reply = pending.result()
                raise ValueError(f"原厂回零任务未启动（{reply.error_code}）{reply.message}")
            if not observed:
                continue
            if state != "idle" or d["mode"] != 1:
                idle_since = None
                continue
            if idle_since is None:
                idle_since = time.monotonic()
            if time.monotonic() - idle_since < 0.4:
                continue
            check = at.call_async(RequestIsAtHome.Request())
            rclpy.spin_until_future_complete(node, check, timeout_sec=2)
            d = sample()
            if check.done() and check.result().res and classify(d) == "idle" and d["mode"] == 1:
                return dict(d, state="idle", homed=True)
            idle_since = None
        raise ValueError("原厂未确认双臂回零完成，未开始复现")
    finally:
        node.destroy_client(at)


def operate(action, node, sample, client):
    import rclpy
    from protocol.srv import TaskOperation

    if action == "home":
        return home_once(node, sample, client)
    d = sample()
    state = classify(d)
    if action == "status" or (action == "stop" and state == "idle"):
        return dict(d, state=state, service=client.service_is_ready())
    if action in ("start", "resume"):
        if state != "idle" or (action == "resume" and d["mode"] != 1):
            raise ValueError("设备不在空闲状态，未开启遥操作")
    elif action != "stop" or state not in ("ready", "teaching"):
        raise ValueError("原厂任务状态已改变，未执行切换")
    if not client.service_is_ready():
        raise ValueError("原厂任务服务未就绪")
    future = client.call_async(request_for(TaskOperation, action))
    rclpy.spin_until_future_complete(node, future, timeout_sec=7)
    if not future.done():
        raise ValueError("原厂请求超时，请核实状态，勿重复操作")
    reply = future.result()
    if not reply.res:
        raise ValueError(f"原厂拒绝请求 {reply.error_code} {reply.message}")
    homing = False
    homed = False
    deadline = time.monotonic() + 40
    since = None
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        d = sample()
        state = classify(d)
        if d["task"][0] not in (0, 3, 6):
            raise ValueError("原厂任务已改变，停止准备")
        if action == "stop" and d["task"][0] == 6 and d["mode"] == 11:
            homing = True
            if d["ready"] and d["planner"] == 3:
                homed = True
        if homing and d["mode"] == 1 and d["planner"] == 3:
            homed = True
        if state == ("idle" if action == "stop" else "ready"):
            if since is None:
                since = time.monotonic()
            # STOP can briefly report idle before the factory return movement.
            settle = 1.5 if action == "stop" and not homed else 0.4
            if time.monotonic() - since > settle:
                return dict(d, state=state, homed=homed)
        else:
            since = None
    raise ValueError("未确认目标状态，请核对实机 " + str(d))


if __name__ == "__main__":
    try:
        if sys.argv[1] == "resume":
            raise ValueError("需要同一进程确认本轮回零")
        main(sys.argv[1])
    except Exception as error:
        print(json.dumps(dict(error=str(error)), ensure_ascii=False))
        sys.exit(1)
