import json, sys, time, threading, queue
import rclpy
from rclpy.qos import qos_profile_sensor_data
from protocol.msg import TeleDeviceIsBound, TaskInfo, ModeControllerEnabledStatus
from protocol.srv import SwitchControllerMode
from protocol.msg import PowerEmergencyInfo, PowerFaultStatus
from controller_manager_msgs.msg import ControllerManagerActivity
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, DurabilityPolicy
import math
from protocol.srv import BindTeleDevice, TaskOperation

target = sys.argv[1]
prefix = "/teleoperation/master/"
rclpy.init()
node = rclpy.create_node(
    "quanta_capture_console", enable_rosout=False, start_parameter_services=False
)
latest = {}
homing = 0
manager = "/realtime_controller_manager/"
switch = node.create_client(SwitchControllerMode, manager + "switch_controller_mode")
node.create_subscription(
    ModeControllerEnabledStatus,
    manager + "mode_controller_enabled_status",
    lambda m: update("controller", m),
    qos_profile_sensor_data,
)
node.create_subscription(
    ControllerManagerActivity,
    "/controller_manager/activity",
    lambda m: update("activity", m),
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
)
node.create_subscription(
    PowerEmergencyInfo,
    "/hal/power/emergency_info",
    lambda m: update("estop", m),
    qos_profile_sensor_data,
)
node.create_subscription(
    PowerFaultStatus,
    "/hal/power/fault_status",
    lambda m: update("fault", m),
    qos_profile_sensor_data,
)
node.create_subscription(
    JointState, "/joint_states", lambda m: update("joints", m), qos_profile_sensor_data
)
names = [
    "master_" + side + "_arm_joint" + str(i)
    for side in ["left", "right"]
    for i in range(1, 7)
]


def controller():
    m = get("controller")
    a = latest.get("activity", (0, None))[1]
    states = {c.name: c.state.label for c in a.controllers} if a else {}
    hardware = {c.name: c.state.label for c in a.hardware_components} if a else {}
    power = get("fault")
    stop = get("estop")
    protected = bool(
        power
        and not power.fault_code
        and stop
        and not stop.emergency_stop
        and all(
            hardware.get("master_" + side + "_arm") == "active"
            for side in ("left", "right")
        )
    )
    positions = [
        states.get("master_" + side + "_arm_joint_controller")
        for side in ("left", "right")
    ]
    joint_hold = positions == ["active", "active"]
    released = positions == ["inactive", "inactive"]
    gravity = [
        states.get(side + "_gravity_compensate_controller") == "active"
        for side in ["left", "right"]
    ]
    j = get("joints")
    pos = dict(zip(j.name, j.position)) if j else {}
    zero = all(abs(pos.get(k, math.inf)) < math.radians(2.5) for k in names)
    mode = m.mode if m else -1
    plan = m.motion_planner_status if m else -1
    ok = bool(protected and m and m.ready and plan != 4 and j)
    return dict(
        local=mode,
        powerOK=protected,
        plan=plan,
        gravity=gravity,
        zero=zero,
        masterReady=ok and mode == 2 and all(gravity) and released and plan in (1, 3),
        held=ok
        and mode == 10
        and plan == 3
        and zero
        and joint_hold
        and not any(gravity),
        available=bool(
            ok
            and switch.service_is_ready()
            and (
                mode in (1, 2, 10)
                or (mode == 0 and zero and joint_hold and not any(gravity))
            )
            and plan in (1, 3)
        ),
    )


def update(key, msg):
    global homing
    previous = latest.get(key, (0, None))[1]
    if key == "task" and msg.type == 6 and msg.status == 3 and not msg.error_code:
        if not previous or previous.type != 6 or previous.status != 3:
            homing += 1
    latest[key] = (time.monotonic(), msg)


node.create_subscription(
    TeleDeviceIsBound,
    prefix + "tele_device_is_bound",
    lambda m: update("bind", m),
    qos_profile_sensor_data,
)
node.create_subscription(
    TaskInfo,
    prefix + "robot_task_info_feedback",
    lambda m: update("task", m),
    qos_profile_sensor_data,
)
bind = node.create_client(BindTeleDevice, prefix + "bind_tele_device")
task = node.create_client(TaskOperation, prefix + "task_operation")


def get(k):
    t, v = latest.get(k, (0, None))
    if time.monotonic() - t < (
        0.2 if k == "joints" else 2.5 if k in ("controller", "estop", "fault") else 1
    ):
        return v


def status():
    b = get("bind")
    t = get("task")
    match = bool(b and b.is_bound and b.device_id == target)
    return dict(
        **controller(),
        homing=homing,
        known=b is not None,
        bound=match,
        other=bool(b and b.is_bound and not match),
        active=bool(
            match
            and t
            and t.type == 3
            and t.status == 3
            and t.teleoperation_info.type == 2
            and not t.error_code
        ),
        idle=bool(match and t and t.status == 1 and t.type == 0 and not t.error_code),
        mode=t.teleoperation_info.tele_mode if t else 0,
        code=[t.type, t.status, t.error_code] if t else [],
    )


def send(cmd):
    s = status()
    if cmd in ("enable", "disable", "gravity", "masterHome") and not s["powerOK"]:
        raise ValueError("主臂硬件尚未就绪")
    if cmd in ("stopSDK", "stopInference", "startSDK"):
        expected = {
            "stopSDK": [5, 3, 0],
            "stopInference": [4, 3, 0],
            "startSDK": [0, 1, 0],
        }
        if (
            not s["bound"]
            or not s["powerOK"]
            or s["plan"] == 4
            or s["code"] != expected[cmd]
        ):
            raise ValueError("任务或设备状态变化，未切换")
        client = task
        req = TaskOperation.Request()
        req.operation_type = 1 if cmd == "startSDK" else 2
        req.task_type = 4 if cmd == "stopInference" else 5
        req.task_operation_request.need_homing = False
    elif cmd in ("masterHome", "gravity"):
        if not s["available"] or not s["bound"]:
            raise ValueError("主臂控制器未就绪")
        if cmd == "gravity" and not (s["held"] and s["active"] and s["mode"] == 2):
            raise ValueError("主臂未到零位或遥操作未就绪")
        if cmd == "masterHome" and not s["idle"]:
            raise ValueError("请等待从臂空闲")
        client = switch
        req = SwitchControllerMode.Request(mode=10 if cmd == "masterHome" else 2)
    elif cmd == "bind" and s["known"] and not s["bound"] and not s["other"]:
        client = bind
        req = BindTeleDevice.Request()
        req.device_id = target
    elif cmd == "enable" and not s["held"]:
        raise ValueError("主臂未在零位保持")
    elif (cmd == "enable" and s["idle"]) or (cmd == "disable" and s["active"]):
        client = task
        req = TaskOperation.Request()
        req.operation_type = 1 if cmd == "enable" else 2
        req.task_type = 3
        detail = req.task_operation_request
        detail.need_homing = cmd == "enable"
        tele = detail.tele_operation_task_request
        tele.type = 2
        tele.tele_mode = 2
        tele.teleoperator_type = 1
    else:
        raise ValueError("绑定或任务状态变化，未执行")
    if not client.service_is_ready():
        raise ValueError("主臂服务未就绪")
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=6)
    if not future.done():
        raise ValueError("请求超时，请核对实机状态，勿重复点击")
    res = future.result()
    if cmd in ("masterHome", "gravity"):
        if res.status != SwitchControllerMode.Response.STATUS_SUCCESS:
            raise ValueError("主臂控制器拒绝切换，状态 " + str(res.status))
        return
    if not res.res:
        raise ValueError("设备拒绝请求，错误码 " + str(res.error_code))


q = queue.Queue()


def incoming():
    for line in sys.stdin:
        q.put(line.strip())
    q.put("quit")


threading.Thread(target=incoming, daemon=True).start()
last = 0
while True:
    rclpy.spin_once(node, timeout_sec=0.05)
    if time.monotonic() - last > 0.25:
        last = time.monotonic()
        print(json.dumps(status()), flush=True)
    if not q.empty():
        line = q.get()
        if line == "quit":
            break
        req = json.loads(line)
        try:
            if time.monotonic() > req["until"]:
                raise ValueError("指令已过期")
            send(req["cmd"])
            error = ""

        except Exception as e:
            error = str(e)
        print(json.dumps(status()), flush=True)
        print(json.dumps(dict(reply=True, error=error, id=req["id"])), flush=True)
