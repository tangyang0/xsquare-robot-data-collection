"""Desktop-only replay. No hardware imports at web server startup."""

import hashlib
import json
import math
import os
import re
import secrets
import threading
import time
from contextlib import ExitStack
from pathlib import Path

from xsquare_data.playback.motion_replay import (
    ACC,
    DT,
    FINAL_TRACKING_RAD,
    INITIAL_TRACKING_RAD,
    SIDES,
    TrackingDeviation,
    VEL,
    Plan,
    plan_episode,
    require,
    run,
    validate,
)
from xsquare_data.playback.replay import ID, file_at, metadata
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.playback.replay_session import Session

ACTIONS = {"physical_check", "physical_start", "physical_stop", "physical_hold"}
# Four ordered RPCs share one bounded response window. A completed slow
# frame retimes the next one. An ambiguous result is never retried.
COMMAND_WINDOW = LIMITS.timeouts_ms.sdk_write / 1000


def hardware(cfg):
    require(
        cfg.get("profile") == "desktop" and cfg.get("desktop_workcell") is True,
        "需要桌面工位配置",
    )
    # Desktop G1 motor limits from the assembly model. Task-specific
    # motion.grip_max belongs to the general control application.
    arms = {}
    for side in SIDES:
        arm = dict(cfg["arms"][side])
        lo = arm.setdefault("gripper_closed_rad", 0.0)
        hi = arm.setdefault("gripper_open_rad", 1.526)
        require(0 <= lo < hi <= 1.526, "G1 夹爪硬件范围无效")
        arms[side] = arm
    return {"arms": arms, "desktop_motion": cfg["motion"]}


def recording_id(folder, pose=False):
    """Bind only the trajectory inputs. Video and live scene are independent."""
    inputs = ["episode.json"] + [f"follower/{side}_{part}.csv"
              for side in SIDES for part in ("arm", "gripper")]
    if pose:
        inputs.extend(f"follower/{side}_arm_pose.csv" for side in SIDES)
    digests = []
    for name in inputs:
        with file_at(folder, name).open("rb") as f:
            digests.append(hashlib.file_digest(f, "sha256").digest())
    if not metadata(folder).get("alignment") and (folder/"videos/front.csv").exists():
        digests.append(hashlib.sha256(file_at(folder,"videos/front.csv").read_bytes()).digest())
    return tuple(digests)


def plan_for(folder, cfg):
    meta = metadata(folder)
    require(meta.get("profile") == "desktop", "只允许本机型桌面记录")
    # plan_episode rejects synthetic/recovered records. rows() validates
    # the actual sample count, finite positions and monotonic clock.
    for side in SIDES:
        for part in ("arm", "gripper"):
            k = side + "_" + part
            require(meta["files"][k]["csv"] == "follower/" + k + ".csv", "从臂映射不符")
            # Aligned rows carry validity, timestamps and frame numbers.
            # rows() and plan_episode() verify the actual data once.
            if meta.get("alignment"):
                continue
            st = meta["stats"][k]
            require(
                st["max_gap_ms"] <= LIMITS.trajectory.max_gap_ms
                and not any(
                    st.get(x) for x in ("nonfinite_rows", "backwards", "duplicates")
                ),
                k + " 数据存在异常",
            )
    hw = hardware(cfg)
    if os.environ.get("XSQUARE_DESKTOP_FOUR") == "1":
        plan = plan_episode(folder, hw, source_timed=True)
        require(not plan.blocked, "；".join(plan.blocked))
        return plan

    def tcp_positions(points):
        import numpy as np
        from xsquare_robot.desktop.kinematics import fk

        return np.hstack([fk(points[:, 7*j:7*j+6], cfg["arms"][side])[0]
                          for j, side in enumerate(SIDES)])

    # Synthetic tests can omit geometry. Live hardware always verifies it
    # at configuration time, then checks every actual command segment again.
    calibrated = all("base_xyz" in cfg["arms"][s] for s in SIDES)
    plan = plan_episode(folder, hw, tcp_positions=tcp_positions if calibrated else None)
    require(not plan.blocked, "；".join(plan.blocked))
    require(not plan.offsets_ns, "30 Hz 复现需要部署桌面四路控制组件")
    return plan


def return_to_start(plan, measured, cfg):
    """Rest-to-rest, all 14 axes. The original recording remains untouched."""
    require(not plan.blocked, "轨迹存在异常")
    require(not plan.offsets_ns, "回起点不能修改记录时间轴")
    hw = hardware(cfg)
    measured = tuple(measured)
    validate([measured, measured], hw)
    target = plan.points[0]
    delta = [b - a for a, b in zip(measured, target, strict=True)]
    # Max |ds/dt| and |d²s/dt²| for s=10t³-15t⁴+6t⁵ are 1.875 and <5.78.
    duration = LIMITS.desktop.return_min_ms / 1000
    for i, diff in enumerate(delta):
        j = i % 7
        v, a = VEL[j], ACC[j]
        if j < 6:
            v = min(v, cfg["motion"]["joint_rad_s"])
            a = min(a, cfg["motion"]["joint_rad_s2"])
        require(v > 0 and a > 0, "关节速度或加速度配置无效")
        duration = max(duration, 1.9 * abs(diff) / v, math.sqrt(6 * abs(diff) / a))
    steps = math.ceil(duration / DT)
    prefix = []
    for k in range(steps):
        t = k / steps
        fraction = t**3 * (10 + t * (-15 + 6 * t))
        prefix.append(tuple(
            min(max(x, y), max(min(x, y), x + fraction * (y - x)))
            for x, y in zip(measured, target)
        ))
    # Let the servos settle before checking feedback at the transition.
    prefix.extend([target] * math.ceil(LIMITS.desktop.return_hold_ms / 1000 / DT))
    points = tuple(prefix) + plan.points
    validate(points, hw)
    return Plan(points, dict(plan.report, approach_steps=len(prefix),
                             duration_s=round((len(points) - 1) * DT, 3)), plan.blocked)


def approach_limit(i):
    return LIMITS.desktop.gripper_initial_rad if i % 7 == 6 else INITIAL_TRACKING_RAD


def match_start(measured, start, *, arrived=False, settled_axes=()):
    # Before motion compare two measurements for unplanned drift. After
    # settling compare servo feedback to the first recorded target instead.
    require(len(measured) == len(start) == 14, "双臂或夹爪反馈不完整")
    for i, (actual, expected) in enumerate(zip(measured, start)):
        grip = i % 7 == 6
        limit = approach_limit(i) if arrived else LIMITS.desktop.preflight_drift_rad
        if arrived and i in settled_axes:
            limit = FINAL_TRACKING_RAD
        error = abs(actual - expected)
        if not error <= limit:
            side = "左" if i < 7 else "右"
            label = side + ("夹爪" if grip else f"臂 J{i % 7 + 1}")
            cause = "未跟踪到记录起点" if arrived else "检查期间姿态变化"
            raise ValueError(f"{label} {cause}，偏差 {error:.5f} rad，允许 {limit:.3f} rad")


def audit_path(points, measured, cfg, fk, checks, *, source_start=None):
    """Both arms and both grippers share one timeline in the scene validator."""
    match_start(measured, points[0])
    positions = []
    grips = []

    def append(q):
        # A dwell repeats the same 14-axis pose. Only deduplicate the
        # collision input, never the timed commands or distinct samples.
        if source_start is not None and positions and (
            positions[-1] == list(q[:6] + q[7:13]) and grips[-1] == [q[6], q[13]]
        ):
            return
        positions.append(list(q[:6] + q[7:13]))
        grips.append([q[6], q[13]])

    append(measured)
    previous = measured
    for k, q in enumerate(points):
        # Also inspect the segment from actual feedback to the first command.
        change = max(abs(x - y) for x, y in zip(previous, q))
        steps = max(1, math.ceil(change / LIMITS.desktop.collision_step_rad))
        for i in range(1, steps + 1):
            x = tuple(a + (b - a) * i / steps for a, b in zip(previous, q))
            append(x)
        if source_start is not None and k > source_start:
            # These are native timestamps, not DT-sized approach steps.
            # Keep every pose in the combined collision audit.
            previous = q
            continue
        for j, side in enumerate(SIDES):
            arm = cfg["arms"][side]
            idx = slice(j * 7, j * 7 + 6)
            a = fk(previous[idx], arm)[0]
            b = fk(q[idx], arm)[0]
            require(math.dist(a, b) <= cfg["motion"]["tcp_mps"] * DT, "TCP 速度超限")
        previous = q
    checks.audit(cfg, positions[0], positions, grips)
    return len(positions)


class DesktopIO:
    """Load robot interfaces only for an explicit physical replay request."""

    def __init__(self, root, permit):
        self.root = root
        self.permit = permit
        self.stack = ExitStack()
        self.session = None
        self.four = None
        self.sent = False
        self.stopped = False
        self.last_health = 0.0
        self.health_error = None
        self.stop_health = threading.Event()
        self.progress = lambda message: None
        self.written = 0
        self.replay_seconds = 0.0
        self.approach_steps = 0
        self.settling = []
        self.settled_axes = ()
        self.approved_source = None

    def __enter__(self):
        try:
            self.connect()
            return self
        except BaseException:
            self.stack.close()
            raise

    def __exit__(self, *exc):
        self.stack.close()

    def configure(self):
        try:
            from xsquare_robot.desktop import settings, workcell
            from xsquare_robot.desktop.kinematics import fk
        except ImportError as exc:
            raise ValueError("缺少 xsquare-robot-core 或其依赖，禁止真机复现") from exc

        require(settings.ROOT == self.root, "机器人配置目录已改变，请重启采集服务")
        for name in (
            "desktop.json",
            "local/desktop.local.json",
            "local/workcell.local.json",
        ):
            require(
                (self.root / "config" / name).is_file(),
                f"缺少机器人配置 config/{name}，禁止真机复现",
            )
        settings.select("desktop")
        self.settings = settings
        self.workcell = workcell
        self.fk = fk
        self.cfg = self.profile()
        self.hardware = hardware(self.cfg)
        self.endpoint = workcell.endpoint(self.cfg)

    def connect(self):
        previous = getattr(self, "cfg", None)
        endpoint = getattr(self, "endpoint", None)
        self.configure()
        if previous is not None:
            require(
                previous == self.cfg and endpoint == self.endpoint,
                "预检过程中配置已改变，请重新检查",
            )
        from xsquare_robot.desktop.checks import Checks
        from xsquare_robot.desktop.robot_sdk.quanta_sdk import SDK, JointStream
        from xsquare_robot.desktop.robot_sdk.sdk_session import Session as SDKSession
        from xsquare_robot.ownership import acquire, lock_path

        self.session_type = SDKSession
        path = lock_path()
        path.parent.mkdir(exist_ok=True)
        lock = self.stack.enter_context(path.open("a+"))
        try:
            acquire(lock)
        except BlockingIOError:
            raise ValueError("控制权已被占用，请先释放其他控制会话")
        self.sdk = SDK()
        self.stack.callback(self.sdk.close)
        self.settings.verify_model(self.sdk, self.cfg)
        info = self.sdk.call("System", "GetStaticInfo", "xr.sdk.RobotStaticInfo")
        require(info.device_sn == self.cfg["device_sn"], "实机序列号与桌面工位不匹配")
        if not hasattr(self, "checks"):
            self.checks = Checks(self.cfg, batch=True)
            self.stack.callback(self.checks.close)
        require(self.checks.cfg == self.cfg and self.checks.endpoint == self.endpoint,
                "预热期间配置已变化")
        self.channels = {}
        for side in SIDES:
            for part in ("arm", "gripper"):
                k = side + "_" + part
                stream = JointStream(
                    self.sdk, "/" + k + "/joint_states", wait_initial=False
                )
                self.stack.callback(stream.close)
                self.channels[k] = stream
        self.health(False)

    def profile(self):
        cfg = self.settings.profile(live=True, name="desktop")
        require(
            cfg.get("hostname")
            and cfg.get("device_sn")
            and cfg.get("desktop_workcell") is True,
            "缺少桌面 hostname、device_sn 或工位配置",
        )
        for k in ("tools", "sdk"):
            self.settings.container(cfg, k)
        self.workcell.geometry(cfg)
        return cfg

    def health(self, active):
        obj = self.sdk.call(
            "RobotStatus",
            "GetRobotStatus",
            "xr.sdk.GetRobotStatusReply",
            self.sdk.message(
                "xr.sdk.GetRobotStatusRequest",
                fields=[
                    "execution.operation_mode", "execution.control_owner",
                    "safety.emergency_stop_active", "safety.fault_alerts",
                ],
            ),
            # Desktop SDK 1.0.2 takes ~1 s even for a filtered reply. Cancelling
            # earlier can crash the server. Never put this RPC on the 20 Hz loop.
            timeout=LIMITS.timeouts_ms.health_rpc / 1000,
        )
        d = json.loads(obj.json)
        safety = d["safety"]
        require(safety["emergency_stop_active"] is False,
                "设备仍处于急停状态，请现场确认安全并恢复使能后再试")
        require(not safety["fault_alerts"],
                "设备有活动故障，请查看设备诊断")
        if active:
            require(d["execution"]["operation_mode"] == "sdk", "SDK 模式已退出")
        else:
            require(
                d["execution"]["operation_mode"] == "idle"
                and not d["execution"]["control_owner"],
                "设备非空闲，请先结束遥操作并释放其他控制会话",
            )
        self.last_health = time.monotonic()

    def monitor_health(self):
        def poll():
            while not self.stop_health.wait(0.05):
                try:
                    self.health(True)
                except Exception as exc:
                    self.health_error = exc
                    return

        thread = threading.Thread(target=poll, name="replay-status", daemon=True)
        thread.start()
        # Do not close the gRPC channel while GetRobotStatus is still running.
        self.stack.callback(thread.join)
        self.stack.callback(self.stop_health.set)

    def read_published(self, previous):
        if self.four is None or self.four.prev != previous:
            return None
        return self.read()

    def read(self, wait=0):
        q = []
        self.ages = []
        self.feedback_stamps = []
        self.feedback_speeds = []
        for side in SIDES:
            for part in ("arm", "gripper"):
                msg = self.channels[side + "_" + part].read(wait=wait)
                names = (
                    self.cfg["arms"][side]["joint_names"]
                    if part == "arm"
                    else [side + "_arm_gripper"]
                )
                require(
                    msg["names"] == names and len(msg["positions"]) == len(names),
                    "关节反馈名称不匹配",
                )
                age = time.time() - msg["stamp"]
                require(-LIMITS.desktop.feedback_future_ms / 1000 <= age
                        < LIMITS.timeouts_ms.joint_feedback / 1000, "关节反馈过期")
                require(all(map(math.isfinite, msg["positions"])), "关节反馈无效")
                values = msg["positions"]
                if (part == "gripper" and -LIMITS.tracking.closed_gripper_bias_rad <= values[0] < 0
                        and self.hardware["arms"][side]["gripper_closed_rad"] == 0):
                    values = (0.0,)
                self.feedback_stamps.append(msg["stamp"])
                speeds = msg.get("velocities") or []
                self.feedback_speeds.extend(speeds if len(speeds) == len(names) else [math.nan]*len(names))
                q.extend(values)
                self.ages.extend([time.time() - msg["stamp"]] * len(values))
        q = tuple(q)
        if self.four and self.four.prev is not None:
            from xsquare_data.playback.motion_replay import TRACKING_RAD

            from .four_stream import tracking_error
            for j, x in enumerate(q):
                if abs(x - self.four.prev[j]) > TRACKING_RAD:
                    raise TrackingDeviation(
                        "跟踪偏差过大 " + tracking_error(q, self.four.prev, j, self.ages[j]),
                        j, x - self.four.prev[j],
                    )
        if self.approach_steps and 0 <= self.approach_steps - self.written < LIMITS.desktop.arrival_window_samples:
            self.settling.append((time.monotonic(), q))
        return q

    def confirm_arrival(self, feedback):
        """Apply the endpoint tolerance only to axes verified at rest."""
        axes = tuple(
            i for i, (actual, target) in enumerate(zip(feedback, self.target))
            if abs(actual - target) > approach_limit(i)
        )
        match_start(feedback, self.target, arrived=True, settled_axes=axes)
        if not axes:
            return
        desktop = LIMITS.desktop
        require(len(self.settling) >= desktop.arrival_min_samples and
                self.settling[-1][0] - self.settling[0][0] >= desktop.arrival_min_ms / 1000,
                "起点稳定反馈不足")
        for i in axes:
            values = [q[i] for _, q in self.settling]
            require(max(values) - min(values) <= desktop.arrival_span_rad and
                    max(abs(x - self.target[i]) for x in values) <= FINAL_TRACKING_RAD,
                    "尚未稳定到达记录起点")
        validate([feedback, feedback], self.hardware)
        self.progress("正在复核到位稳定性与起点路径")
        # Validate the measured pose and its connection to the approved path.
        # Never issue a compensating overshoot or block the stop watchdog.
        from concurrent.futures import ThreadPoolExecutor
        pool = ThreadPoolExecutor(max_workers=1)
        self.stack.callback(pool.shutdown)
        audit = pool.submit(audit_path, (feedback, self.target), feedback,
                            self.cfg, self.fk, self.checks)
        deadline = time.monotonic() + LIMITS.timeouts_ms.arrival_path / 1000
        while not audit.done():
            self.check()
            require(time.monotonic() < deadline, "起点路径复核超时")
            time.sleep(0.01)
        audit.result()
        self.check()
        fresh = self.read()
        match_start(fresh, feedback)
        match_start(fresh, self.target, arrived=True, settled_axes=axes)
        require(all(abs(fresh[i] - feedback[i]) <= desktop.arrival_span_rad for i in axes),
                "起点复核期间姿态发生变化")
        self.settled_axes = axes
        print("起点稳定性复核通过", {i: round(fresh[i]-self.target[i], 6) for i in axes},
              flush=True)

    def home_for_replay(self, client):
        from concurrent.futures import ThreadPoolExecutor
        from .teach import factory
        self.progress("正在请求原厂双臂回零")
        self.check()
        self.verify_configuration()
        self.health(False)
        with ThreadPoolExecutor(max_workers=1) as pool:
            def request():
                self.check()
                return factory(client, "home")
            job = pool.submit(request)
            while not job.done():
                if not self.permit():
                    if not job.cancel():
                        self.sent = True
                        self.abort()
                    raise ValueError("回零期间复现已取消")
                time.sleep(0.01)
            reply = job.result()
        self.check()
        require(reply.get("homed") and reply.get("state") == "idle", "原厂双臂回零未确认")
        self.health(False)

    def audit(self, plan, *, approach=False):
        self.approved_source = None
        source_start = None
        # Match the native subscriber cold-start timeout. Streaming reads remain nonblocking.
        measured = self.read(LIMITS.timeouts_ms.first_feedback / 1000)
        if plan.offsets_ns:
            from .source_replay import device_model, validate_source
            require(os.environ.get("XSQUARE_DESKTOP_FOUR") == "1", "原始时钟需要四路控制")
            model = (self.model_future.result() if getattr(self, "model_future", None)
                     else device_model(self.cfg["containers"]["tools"]))
            # Reuse validation only for this plan and the same device model.
            if getattr(self, "validated_source", None) != (id(plan), model):
                validate_source(plan, model)
            self.source_message = f"按记录目标复现 {plan.report['duration_s']:.3f} 秒"
            print(self.source_message, flush=True)
            source_start = 0
        self.program = None if plan.offsets_ns else plan
        points = plan.points
        if approach:
            match_start(measured, points[0], arrived=True)
            # The measured home pose belongs only to the collision audit.
            points = (measured,) + points
        self.replay_seconds = plan.report["duration_s"]
        self.approach_steps = 0
        self.first = points[0]
        self.target = plan.points[0]
        self.progress("正在检查复现路径" + (" · " + self.source_message if plan.offsets_ns else ""))
        started = time.monotonic()
        count = audit_path(points, measured, self.cfg, self.fk, self.checks, source_start=source_start)
        print(f"Replay 路径检查 {time.monotonic()-started:.3f}s 共 {count} 点",flush=True)
        # With a return segment, ready() immediately takes the live snapshot
        # before SDK handover. A standalone audit must check it here.
        if not approach:
            self.verify_configuration()
            match_start(self.read(), self.first)
            self.health(False)
        if plan.offsets_ns:
            self.approved_source = plan
        return count

    def verify_configuration(self):
        require(
            self.profile() == self.cfg
            and self.workcell.endpoint(self.cfg) == self.endpoint,
            "工位或硬件配置已改变",
        )

    def ready(self):
        # Only after a fresh path audit and while the initiating page is live.
        require((self.approved_source is not None) == (os.environ.get("XSQUARE_DESKTOP_FOUR") == "1"),
                "复现时钟或执行方式已变化")
        self.progress("正在申请控制权")
        self.check()
        self.verify_configuration()
        self.health(False)
        match_start(self.read(), self.first)
        self.check()
        session = self.session_type()
        self.stack.callback(session.close)
        self.session = session
        session.start_heartbeat()
        for service, method, typ, mode in [
            ("System", "SetWorkMode", "RobotModeParam", 3),
            (
                "RobotControl",
                "SetManipulatorControlMode",
                "ManipulatorControlModeParam",
                1,
            ),
        ]:
            self.check()
            result = self.sdk.call(
                service, method, "xr.sdk.ExecutionResult",
                self.sdk.message("xr.sdk." + typ, mode=mode), timeout=LIMITS.timeouts_ms.switch_mode / 1000,
            )
            session.check_result(result, method)
        self.required = {
            self.cfg["controllers"][k]
            for k in (
                "left_arm_joint",
                "right_arm_joint",
                "left_gripper",
                "right_gripper",
                "safety",
            )
        }
        require(len(self.required) == 5 and all(self.required), "控制器配置不完整")
        # The ROS publisher verifies active controllers before announcing
        # readiness and on every write. Query the list once at handover.
        if self.approved_source is None:
            require(self.required <= self.checks.controllers(), "桌面运动控制器未就绪")
        self.health(True)
        self.monitor_health()
        self.stack.callback(session.stop.set)
        if os.environ.get("XSQUARE_DESKTOP_FOUR") == "1":
            from .four_stream import FourStream
            self.progress("正在连接双臂和两只夹爪")
            if self.four is None:
                self.four = FourStream(self.cfg["containers"]["tools"])
                self.stack.callback(self.four.close)
            self.four.activate()
            self.four.expect("ready", LIMITS.timeouts_ms.four_ready / 1000)
            self.check()
            require(self.required <= self.checks.controllers(), "桌面运动控制器未就绪")
        self.verify_configuration()
        match_start(self.read(), self.first)
        self.check()

    def check(self):
        require(self.permit() and not self.stopped, "复现授权结束")
        if self.session:
            self.session.check()
            if self.health_error is not None:
                raise RuntimeError(f"设备状态检查失败：{self.health_error}")
            if self.last_health:
                require(time.monotonic() - self.last_health < LIMITS.timeouts_ms.health / 1000, "安全状态反馈超时")

    def write(self, q):
        period_start = time.monotonic()
        self.check()
        if self.approach_steps and self.written == self.approach_steps:
            match_start(self.read(), self.target, arrived=True, settled_axes=self.settled_axes)
        if self.approved_source is not None or self.written < self.approach_steps:
            self.progress("正在回到记录起点")
        elif (self.written - self.approach_steps) % 5 == 0:
            elapsed = (self.written - self.approach_steps) * DT
            self.progress(f"真机复现中 · {elapsed:.1f} / {self.replay_seconds:.1f} 秒")
        if self.four is not None:
            if self.written == self.approach_steps:
                self.four.started = time.monotonic()
            self.four.segment(q, self)
            if self.written == 0 and hasattr(self,"clicked_at"):
                print(f"Replay 请求到首指令回执 {time.monotonic()-self.clicked_at:.3f}s",flush=True)
            self.written += 1
            self.check()
            return
        until = period_start + COMMAND_WINDOW
        for j, side in enumerate(SIDES):
            for part, method, typ, fields in (
                (
                    "Arm",
                    "SetJointPositions",
                    "JointPositions",
                    dict(positions=list(q[j * 7 : j * 7 + 6])),
                ),
                (
                    "Gripper",
                    "SetPosition",
                    "GripperPosition",
                    dict(position=q[j * 7 + 6]),
                ),
            ):
                self.check()
                channel = side.title() + part + "Controller"
                remaining = until - time.monotonic()
                require(remaining > 0, f"第 {self.written} 帧 {channel} 下发超时")
                req = self.sdk.message("xr.sdk." + typ, **fields)
                self.sent = True
                try:
                    result = self.sdk.call(
                        channel, method, "xr.sdk.ExecutionResult", req, timeout=remaining,
                    )
                except Exception as exc:
                    elapsed = (time.monotonic() - period_start) * 1000
                    raise RuntimeError(
                        f"第 {self.written} 帧 {channel}.{method} 应答未确认，"
                        f"本帧耗时 {elapsed:.1f} ms，已停止下发。{exc}"
                    ) from exc
                self.session.check_result(result, method)
                require(time.monotonic() <= until, f"第 {self.written} 帧 {channel} 响应超时")
        self.written += 1
        self.check()

    def abort(self):
        self.stopped = True
        if self.sent:
            self.sdk.execute(
                "RobotControl",
                "EmergencyStop",
                self.sdk.message("google.protobuf.Empty"),
            )


class DesktopSession(Session):
    """One-use browser tickets. Only the confirmed worker may request factory homing."""

    # No control or motion before the first hold. Subsequent holds use web_heartbeat.
    startup_ms = LIMITS.browser_ms.request

    def __init__(self, base=None, io_type=DesktopIO, *, device_sn=None):
        super().__init__(Path(base).resolve() if base else None)
        self.io_type = io_type
        self.device_sn = device_sn
        self.checking = False
        self.cancelled = threading.Event()
        self.cancelled.set()
        self.first_pulse = threading.Event()
        self.plan_lock = threading.Lock()
        self.cached_plan = None
        self.resume_key = ""
        self.teach_client = None
        self.preview_thread = None
        self.warm_lock = threading.Lock()
        self.warm_checks = None

    def discard_checks(self, expected=None):
        with self.warm_lock:
            item = self.warm_checks
            if item is None or (expected is not None and item is not expected):
                return
            self.warm_checks = None
        item.close()

    def warm(self, candidate, rec):
        from xsquare_robot.desktop.checks import Checks
        if not hasattr(Checks, "prepare"):
            return
        with self.warm_lock:
            if self.warm_checks is not None:
                return
        checks = Checks(candidate.cfg, batch=True)
        try:
            checks.prepare()
            with self.warm_lock:
                if rec.stopping.is_set() or self.active or self.warm_checks is not None:
                    return
                timer = threading.Timer(90, self.discard_checks, args=(checks,))
                timer.daemon = True
                timer.start()
                self.warm_checks = checks
                checks = None
        except Exception as exc:
            print(f"Replay 模型预热失败，将重新加载 {exc}", flush=True)
        finally:
            if checks is not None:
                checks.close()

    def use_checks(self, io, stack):
        with self.warm_lock:
            checks, self.warm_checks = self.warm_checks, None
        if checks is None:
            return False
        if (checks.cfg != self.cfg or checks.endpoint != self.endpoint
                or checks.p.poll() is not None):
            checks.close()
            return False
        stack.callback(checks.close)
        io.checks = checks
        return True

    def source_plan(self, folder, candidate, before):
        # Cache at most one immutable recording snapshot. Live pose, path
        # approval, control ownership and SDK connections are never cached.
        with self.plan_lock:
            key = (folder, before, candidate.cfg, os.environ.get("XSQUARE_DESKTOP_FOUR"))
            if self.cached_plan and self.cached_plan[0] == key:
                return self.cached_plan[1]
            plan = plan_for(folder, candidate.cfg)
            if plan.offsets_ns:
                from .source_replay import device_model, validate_source
                model = device_model(candidate.cfg["containers"]["tools"])
                validate_source(plan, model)
                require(recording_id(folder) == before, "记录已变化，请刷新后再试")
                self.cached_plan = (key, plan, model)
            else:
                require(recording_id(folder) == before, "记录已变化，请刷新后再试")
            return plan

    def preview(self, rec, ident):
        if os.environ.get("XSQUARE_DESKTOP_FOUR") != "1":
            return
        def compute():
            try:
                folder = rec.root / ident
                if folder != folder.resolve():
                    return
                candidate = self.io_type(self.base, lambda: False)
                candidate.configure()
                before = recording_id(folder)
                if not self.active and not self.checking:
                    threading.Thread(target=self.warm, args=(candidate,rec), daemon=True).start()
                self.source_plan(folder, candidate, before)
            except Exception as exc:
                print("Replay 预计算未完成", str(exc)[:160], flush=True)

        with rec.mutex:
            if (rec.db or rec.pending or rec.stopping.is_set() or rec.capture_task
                    or self.active or self.checking or
                    (self.preview_thread and self.preview_thread.is_alive())):
                return
            self.preview_thread = threading.Thread(target=compute, daemon=True)
            self.preview_thread.start()

    def preflight(self, root, ident, *, approach=False, mode="joint_pos"):
        require(isinstance(ident, str) and re.fullmatch(ID, ident), "记录编号无效")
        folder = root / ident
        require(folder == folder.resolve(), "无效路径")
        candidate = self.io_type(self.base, lambda: False)
        plan = None
        if isinstance(candidate, DesktopIO) or approach:
            candidate.configure()
            before = recording_id(folder)
            plan = self.source_plan(folder, candidate, before)
            cached = self.cached_plan
            self.source_model = cached[2] if cached and cached[1] is plan else None
            self.recording = before
            require(not self.cancelled.is_set(), "已取消")
            if mode == "end_pose":
                from .end_pose import attach_poses
                snapshot = recording_id(folder, pose=True)
                require(snapshot[:-2] == before, "记录已变化")
                plan = attach_poses(folder, plan)
                require(recording_id(folder, pose=True) == snapshot, "末端记录已变化")
                self.recording = snapshot
            if approach:
                # This ticket binds the file/config snapshot only. Live feedback
                # and the complete path are checked once, in the active worker.
                if self.device_sn:
                    require(candidate.cfg.get("device_sn") == self.device_sn, "设备序列号不符")
                return folder, plan, candidate.cfg, candidate.endpoint, None
        with candidate as io:
            if self.device_sn:
                require(
                    io.cfg.get("device_sn") == self.device_sn,
                    "采集配置与运动设备序列号不符",
                )
            if plan is None:
                plan = plan_for(folder, io.cfg)
            checked = io.audit(plan)
            return (folder, plan, io.cfg, io.endpoint, checked)

    def handle(self, body, rec):
        cmd = body["cmd"]
        if cmd not in ACTIONS:
            raise ValueError("仅允许桌面复现指令")

        def ready(*_):
            require(
                not rec.db and not rec.stopping.is_set(),
                "仍在录制或服务正在退出",
            )

        with rec.mutex:
            if cmd == "physical_stop":
                # A stop must still work after loss of the ticket or invalid feedback.
                self.cancelled.set()
                self.first_pulse.set()
                self.deadline = 0
                self.ticket = ""
                return dict(active=self.active, note="请求停止")
            ready()
            if cmd == "physical_check" and getattr(rec, "teaching_owned", False):
                require(
                    body.get("switch_teach") is True
                    and body.get("return_to_start") is True
                    and rec.capture_task and self.teach_client,
                    "请从本次采集任务进入回放页切换遥操作",
                )
            require(not self.checking, "正在预检")
            if cmd in ("physical_start", "physical_hold"):
                require(
                    body.get("id") == getattr(self, "ident", None), "所选记录已改变"
                )
            if cmd != "physical_check":
                if cmd == "physical_start":
                    require(
                        not self.active
                        and self.ticket
                        and self.ticket == body.get("ticket"),
                        "预检已过期",
                    )
                    require(
                        self.approach == (body.get("return_to_start") is True),
                        "复现方式已更改，请刷新页面",
                    )
                    require(body.get("mode", "joint_pos") == self.replay_mode, "复现模式已变化")
                    self.recorder = rec
                    self.cancelled.clear()
                    self.first_pulse.clear()
                result = self.command(cmd[9:], body, rec.root, ready, rec.mutex)
                if cmd == "physical_hold" and result["active"]:
                    self.first_pulse.set()
                return result
            require(not self.active, "正在复现")
            self.ticket = ""
            self.checking = True
            self.cancelled.clear()
        try:
            self.clicked_at = time.monotonic()
            approach = body.get("return_to_start") is True
            mode = body.get("mode", "joint_pos")
            require(mode == "joint_pos" or (mode == "end_pose" and approach), "复现模式无效")
            folder, plan, cfg, endpoint, count = self.preflight(
                rec.root, body["id"], approach=approach, mode=mode
            )
            with rec.mutex:
                require(not self.cancelled.is_set() and not rec.stopping.is_set(), "预检已取消")
                ready()
                self.replay_mode = mode
                self.approach = approach
                self.ident = body["id"]
                self.folder = folder
                self.plan = plan
                self.cfg = cfg
                self.endpoint = endpoint
                self.first = plan.points[0]
                self.ref = {}
                self.expiry = time.monotonic() + LIMITS.timeouts_ms.ticket / 1000
                self.ticket = secrets.token_urlsafe(24)
                return dict(
                    ticket=self.ticket,
                    reasons=[],
                    seconds=plan.report["duration_s"],
                    notes=[
                        "将先执行原厂回零，再从首帧复现" if approach
                        else f"路径检查完成，共 {count} 个采样点。",
                        *plan.report["notes"],
                    ],
                )
        finally:
            with rec.mutex:
                self.checking = False

    def worker(self, ready, mutex):
        def permit():
            if self.cancelled.is_set() or time.monotonic() >= self.deadline:
                return False
            try:
                ready()
            except ValueError:
                return False
            return True

        def guard():
            require(permit(), "已停止或通信中断")

        final = "已停止"
        io = None
        try:
            self.note = "正在准备真机复现"
            require(self.first_pulse.wait(max(0, self.deadline - time.monotonic())),
                    "未收到网页保持信号")
            guard()
            from .teach import release_for_replay
            homed = release_for_replay(getattr(self, "recorder", None), self, guard)
            guard()
            self.note = "正在核对设备和控制状态"
            with ExitStack() as stack:
                io = self.io_type(self.base, permit)
                if isinstance(io, DesktopIO) and self.plan.offsets_ns:
                    from concurrent.futures import ThreadPoolExecutor
                    from .source_replay import device_model
                    from .four_stream import FourStream
                    container = self.cfg["containers"]["tools"]
                    pool = stack.enter_context(ThreadPoolExecutor(max_workers=1))
                    io.model_future = pool.submit(device_model, container)
                    io.clicked_at = self.clicked_at
                    io.validated_source = (id(self.plan), self.source_model)
                    warm = self.use_checks(io, stack)
                    print(f"Replay 准备 {time.monotonic()-self.clicked_at:.3f}s 模型预热={warm}", flush=True)
                    # This process subscribes only until ready() authorizes
                    # publisher creation after the audit and SDK handover.
                    io.four = FourStream(container)
                    stack.callback(io.four.close)
                stack.enter_context(io)
                require(
                    io.cfg == self.cfg and io.endpoint == self.endpoint,
                    "工位或限位配置变化",
                )
                if self.approach or self.plan.offsets_ns:
                    require(recording_id(self.folder, bool(self.plan.poses)) == self.recording, "记录已变化，请刷新后再试")
                    plan = self.plan
                else:
                    plan = plan_for(self.folder, io.cfg)
                    require(plan == self.plan, "记录已变化，请刷新后再试")
                guard()
                io.progress = lambda message: setattr(self, "note", message)
                if plan.poses:
                    from .pose_dispatch import Dispatcher
                    io.progress("正在准备原厂 30 Hz 末端分发器")
                    io.dispatcher = Dispatcher(plan, stack)
                    guard()
                if self.approach and not homed:
                    io.home_for_replay(self.teach_client)
                    guard()
                io.audit(plan, approach=self.approach)
                guard()
                elapsed = None
                if plan.offsets_ns:
                    from .source_replay import execute
                    elapsed = execute(io.approved_source, io)
                else:
                    run(io.program if self.approach else plan, io)
            final = "复现完成，已结束控制会话"
            if elapsed is not None:
                delivery = "末端 ROS 发布" if plan.poses else "四路发布"
                final += f" · 原始轨迹 {plan.report['duration_s']:.3f} 秒，{delivery} {elapsed:.3f} 秒"
        except Exception as exc:
            from .source_replay import ReplayStopped
            if isinstance(exc, ReplayStopped):
                final = str(exc)
            else:
                prefix = "复现中断，请检查设备。" if getattr(io, "sent", False) else "未启动复现 · "
                final = prefix + str(exc)[:350]
        finally:
            print(f"桌面复现 {self.ident} {final}", flush=True)
            with mutex:
                self.note = final
                if final.startswith("复现完成"):
                    self.released_at = time.monotonic()
                self.deadline = 0
                self.active = False
                self.cancelled.set()
