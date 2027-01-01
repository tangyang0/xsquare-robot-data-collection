"""Desktop-only replay. No hardware imports at web server startup."""

from contextlib import ExitStack
import fcntl
import json
import math
from pathlib import Path
import re
import secrets
import sys
import threading
import time

from motion_replay import DT, SIDES, metrics, plan_episode, require, run, validate
from replay import ID, metadata
from replay_session import Session

ACTIONS = {"physical_check", "physical_start", "physical_stop", "physical_hold"}


def hardware(cfg):
    require(
        cfg.get("profile") == "desktop" and cfg.get("desktop_workcell") is True,
        "需要桌面工位配置",
    )
    limit = min(float(cfg["motion"]["grip_max"]), 0.31)
    require(math.isfinite(limit) and limit > 0, "夹爪开度限制无效")
    return {
        "arms": {
            side: {
                **cfg["arms"][side],
                "gripper_closed_rad": 0.0,
                "gripper_open_rad": limit,
            }
            for side in SIDES
        }
    }


def plan_for(folder, cfg):
    meta = metadata(folder)
    require(meta.get("profile") == "desktop", "只允许本机型桌面记录")
    require(
        not meta.get("synthetic") and meta.get("task") != "Offline test",
        "离线演示数据不能用于真机复现",
    )
    require(
        not meta.get("warnings") and not meta.get("recovered"),
        "异常或恢复记录禁止实机复现",
    )
    for side in SIDES:
        for part in ("arm", "gripper"):
            k = side + "_" + part
            require(meta["files"][k]["csv"] == "follower/" + k + ".csv", "从臂映射不符")
            st = meta["stats"][k]
            require(
                st["count"] > 1
                and st["max_gap_ms"] <= 100
                and not any(
                    st.get(x) for x in ("nonfinite_rows", "backwards", "duplicates")
                ),
                k + " 数据存在异常",
            )
    hw = hardware(cfg)
    plan = plan_episode(folder, hw)
    require(not plan.blocked, "；".join(plan.blocked))
    for low, _ in plan.report["gripper_range_rad"]:
        require(low >= -0.002, "桌面夹爪低于闭合反馈容差")
    validate(plan.points, hw)
    motion = cfg["motion"]
    require(
        math.isfinite(motion["tcp_mps"]) and 0 < motion["tcp_mps"] <= 0.30,
        "桌面 TCP 速度配置无效",
    )
    v, a, _, _ = metrics(
        [
            tuple(0.0 if j in (6, 13) else x for j, x in enumerate(q))
            for q in plan.points
        ]
    )
    require(
        v <= motion["joint_rad_s"] + 1e-9 and a <= motion["joint_rad_s2"] + 1e-9,
        "轨迹超过桌面机限速或加速度",
    )
    return plan


def match_start(measured, start):
    require(
        len(measured) == len(start) == 14
        and all(abs(x - y) <= 0.008 for x, y in zip(measured, start)),
        "双臂或夹爪与记录起点相差超过 0.008 rad。请先核对起始姿态，不会自动回零",
    )


def audit_path(points, measured, cfg, fk, checks):
    """Both arms and both grippers share one timeline in the scene validator."""
    match_start(measured, points[0])
    positions = []
    grips = []

    def append(q):
        positions.append(list(q[:6] + q[7:13]))
        grips.append([q[6], q[13]])

    append(measured)
    previous = measured
    for q in points:
        # Also inspect the segment from actual feedback to the first command.
        steps = max(1, math.ceil(max(abs(x - y) for x, y in zip(previous, q)) / 0.003))
        for i in range(1, steps + 1):
            x = tuple(a + (b - a) * i / steps for a, b in zip(previous, q))
            append(x)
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
    """Use the console's official local SDK transport and native feedback."""

    def __init__(self, root, permit):
        self.root = root
        self.permit = permit
        self.stack = ExitStack()
        self.session = None
        self.sent = False
        self.stopped = False
        self.last_health = 0.0

    def __enter__(self):
        try:
            self.connect()
            return self
        except BaseException:
            self.stack.close()
            raise

    def __exit__(self, *exc):
        self.stack.close()

    def connect(self):
        from src.robots.desktop import settings, workcell
        from src.robots.desktop.kinematics import fk
        from src.robots.desktop.checks import Checks
        from src.robots.desktop.robot_sdk.quanta_sdk import SDK, JointStream
        from src.robots.desktop.robot_sdk.sdk_session import Session as SDKSession

        require(Path(settings.ROOT).resolve() == self.root, "控制台源码路径不匹配")
        settings.select("desktop")
        self.settings = settings
        self.workcell = workcell
        self.fk = fk
        self.session_type = SDKSession
        self.cfg = self.profile()
        self.hardware = hardware(self.cfg)
        self.endpoint = workcell.endpoint(self.cfg)
        path = Path.home() / ".dreamlabs/arms.lock"
        path.parent.mkdir(exist_ok=True)
        lock = self.stack.enter_context(path.open("a+"))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError("控制权已被占用，请先释放原控制台")
        self.sdk = SDK()
        self.stack.callback(self.sdk.close)
        settings.verify_model(self.sdk, self.cfg)
        info = self.sdk.call("System", "GetStaticInfo", "xr.sdk.RobotStaticInfo")
        require(info.device_sn == self.cfg["device_sn"], "实机序列号与桌面工位不匹配")
        self.checks = Checks(self.cfg)
        self.stack.callback(self.checks.close)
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
            self.sdk.message("xr.sdk.GetRobotStatusRequest"),
            timeout=0.5,
        )
        d = json.loads(obj.json)
        require(
            d["safety"]["emergency_stop_active"] is False
            and not d["safety"]["fault_alerts"],
            "急停或硬件故障",
        )
        if active:
            require(d["execution"]["operation_mode"] == "sdk", "SDK 模式已退出")
        else:
            require(not d["execution"]["control_owner"], "已有控制会话，请先释放")
        self.last_health = time.monotonic()

    def read(self, wait=0):
        q = []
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
                require(-0.1 <= time.time() - msg["stamp"] < 0.2, "关节反馈过期")
                require(all(map(math.isfinite, msg["positions"])), "关节反馈无效")
                q.extend(msg["positions"])
        return tuple(q)

    def audit(self, plan):
        self.first = plan.points[0]
        measured = self.read(3)
        count = audit_path(plan.points, measured, self.cfg, self.fk, self.checks)
        self.verify_configuration()
        match_start(self.read(), self.first)
        self.health(False)
        return count

    def verify_configuration(self):
        require(
            self.profile() == self.cfg
            and self.workcell.endpoint(self.cfg) == self.endpoint,
            "工位或硬件配置已改变",
        )

    def ready(self):
        # Called only by run(), after a fresh path audit and operator hold.
        self.check()
        self.verify_configuration()
        self.health(False)
        match_start(self.read(), self.first)
        self.check()
        session = self.session_type()
        self.stack.callback(session.close)
        self.session = session
        session.beat()
        session.thread = threading.Thread(target=session._run, daemon=True)
        session.thread.start()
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
            self.sdk.execute(
                service, method, self.sdk.message("xr.sdk." + typ, mode=mode)
            )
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
        require(
            len(self.required) == 5
            and all(self.required)
            and self.required <= self.checks.controllers(),
            "桌面运动控制器未就绪",
        )
        self.health(True)
        self.verify_configuration()
        match_start(self.read(), self.first)
        self.check()

    def check(self):
        require(self.permit() and not self.stopped, "复现授权结束")
        if self.session:
            self.session.check()

    def write(self, q):
        period_start = time.monotonic()
        self.check()
        if time.monotonic() - self.last_health > 0.5:
            self.health(True)
            self.check()
        until = period_start + DT * 0.9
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
                remaining = until - time.monotonic()
                require(remaining > 0, "下发超时")
                req = self.sdk.message("xr.sdk." + typ, **fields)
                self.sent = True
                result = self.sdk.call(
                    side.title() + part + "Controller",
                    method,
                    "xr.sdk.ExecutionResult",
                    req,
                    timeout=remaining,
                )
                self.session._check(result, method)
                require(time.monotonic() <= until, "本周期指令响应超时")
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
    """One-use browser tickets. No wheeled routes, controller takeover or homing."""

    def __init__(self, console, io_type=DesktopIO):
        super().__init__(Path(console).resolve())
        self.io_type = io_type
        self.checking = False
        self.cancelled = threading.Event()
        self.cancelled.set()

    def preflight(self, root, ident):
        require(isinstance(ident, str) and re.fullmatch(ID, ident), "记录编号无效")
        folder = root / ident
        require(folder == folder.resolve(), "无效路径")
        with self.io_type(self.base, lambda: False) as io:
            plan = plan_for(folder, io.cfg)
            checked = io.audit(plan)
            return (folder, plan, io.cfg, io.endpoint, checked)

    def handle(self, body, rec):
        cmd = body["cmd"]
        if cmd not in ACTIONS:
            raise ValueError("仅允许桌面复现指令")

        def ready(*_):
            require(
                not rec.db and not rec.pending and not rec.stopping.is_set(),
                "采集或转码中，禁止复现",
            )

        with rec.mutex:
            if cmd == "physical_stop":
                # A stop must still work after loss of the ticket or invalid feedback.
                self.cancelled.set()
                self.deadline = 0
                self.ticket = ""
                return dict(active=self.active, note="请求停止")
            ready()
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
                    self.cancelled.clear()
                return self.command(cmd[9:], body, rec.root, ready, rec.mutex)
            require(not self.active, "正在复现")
            self.ticket = ""
            self.checking = True
            self.cancelled.clear()
        try:
            folder, plan, cfg, endpoint, count = self.preflight(rec.root, body["id"])
            with rec.mutex:
                ready()
                require(not self.cancelled.is_set(), "预检已取消")
                self.ident = body["id"]
                self.folder = folder
                self.plan = plan
                self.cfg = cfg
                self.endpoint = endpoint
                self.first = plan.points[0]
                self.ref = {}
                self.expiry = time.monotonic() + 45
                self.ticket = secrets.token_urlsafe(24)
                return dict(
                    ticket=self.ticket,
                    reasons=[],
                    seconds=plan.report["duration_s"],
                    notes=[
                        f"桌面工位检查完成，共 {count} 个采样点。启动前将再次检查。",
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
            require(permit(), "已松开或通信中断")

        final = "已停止"
        try:
            until = time.monotonic() + 1.5
            while time.monotonic() < until:
                guard()
                time.sleep(0.025)
            guard()
            self.note = "重新核对桌面工位和轨迹"
            with self.io_type(self.base, permit) as io:
                require(
                    io.cfg == self.cfg and io.endpoint == self.endpoint,
                    "工位或限位配置变化",
                )
                plan = plan_for(self.folder, io.cfg)
                require(plan == self.plan, "记录已变化，请重新预检")
                guard()
                io.audit(plan)
                guard()
                self.note = "桌面双臂复现中"
                run(plan, io)
            final = "复现完成，已结束控制会话"
        except Exception as exc:
            final = "复现中断，请检查设备。" + str(exc)[:350]
        finally:
            with mutex:
                self.note = final
                self.deadline = 0
                self.active = False
                self.cancelled.set()


def install(path):
    root = Path(path).expanduser().resolve()
    require(
        (root / "src/robots/desktop/checks.py").is_file(),
        "需要 xsquare-robot-console 仓库",
    )
    sys.path.insert(0, str(root))
    return DesktopSession(root)
