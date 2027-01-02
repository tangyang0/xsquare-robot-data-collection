"""Recorder-side exclusive, short-lived motion session. No hardware imports."""

import sys
from importlib.util import find_spec
import json, math, secrets, subprocess, time, threading
from xsquare_data.site_config import robot_home
from xsquare_data.paths import ROOT
from xsquare_data.playback.replay import ID, metadata
import re
from xsquare_data.playback.motion_replay import plan_episode, require
from xsquare_data.playback.replay_limits import LIMITS


WORKER = "xsquare_data.wheeled.replay_worker"


class Session:
    startup_ms = LIMITS.timeouts_ms.web_heartbeat

    def __init__(self, base=None):
        self.base = base or robot_home()
        self.ticket = ""
        self.active = False
        self.deadline = 0
        self.note = ""
        self.thread = None
        self.home = False

    def check(self, root, ident, ready, *, mode="joint_pos", home=False):
        require(not self.active, "已有复现任务")
        self.ticket = ""
        require(re.fullmatch(ID, ident), "记录编号无效")
        folder = root / ident
        require(folder == folder.resolve(), "无效路径")
        m = metadata(folder)
        profile = self.base / "config/wheeled.json"
        require(profile.is_file(), "缺少机器人配置 config/wheeled.json，禁止真机复现")
        hw = json.loads(profile.read_text())
        plan = plan_episode(folder, hw)
        require(mode in ("end_pose", "joint_pos"), "未知复现模式")
        if mode == "end_pose":
            from .poses import attach_poses
            plan = attach_poses(folder, plan, "wheeled")
        self.home = home
        reasons = list(plan.blocked)
        if plan.offsets_ns:
            from xsquare_data.wheeled.grid import validate_grid
            validate_grid(plan, hw)
        if not hw.get("motion_enabled") or not hw.get("physical_setup_confirmed"):
            reasons.append("未确认机器人运动配置")
        if find_spec("xsquare_robot") is None:
            reasons.append("未安装 xsquare-robot-core，禁止真机复现")
        if m.get("profile", "wheeled") != "wheeled":
            reasons.append("记录与轮式机型不匹配")
        for side in ("left", "right"):
            for part in ("arm", "gripper"):
                key = f"{side}_{part}"
                if m.get("files", {}).get(key, {}).get("csv") != f"follower/{key}.csv":
                    reasons.append(key + " 从臂数据映射不符")
        self.ref = {int(k): v for k, v in m["reference"].items()}
        self.first = () if home else plan.points[0]
        try:
            ready(self.ref, self.first)
        except ValueError as e:
            reasons.append(str(e))
        if not reasons:
            self.ticket = secrets.token_urlsafe(24)
            self.expiry = time.monotonic() + LIMITS.timeouts_ms.ticket / 1000
            self.folder = folder
            self.plan = plan
        self.note = ""
        return dict(
            ticket=self.ticket,
            reasons=reasons,
            seconds=plan.report["duration_s"],
            notes=plan.report["notes"],
            advisories=plan.report["advisories"],
        )

    def command(self, cmd, body, root, ready, mutex):
        if cmd == "check":
            return self.check(root, body["id"], ready)
        require(
            self.ticket and secrets.compare_digest(body.get("ticket", ""), self.ticket),
            "预检已失效，请重新检查",
        )
        now = time.monotonic()
        if cmd == "stop":
            self.deadline = 0
            if not self.active:
                self.ticket = ""
            return dict(active=self.active, note=self.note)
        if cmd == "hold":
            if self.active:
                require(now < self.deadline, "保持信号超时，已请求停止")
                self.deadline = now + LIMITS.timeouts_ms.web_heartbeat / 1000
            return dict(active=self.active, note=self.note)
        require(cmd == "start" and body.get("confirmed") is True, "未确认工作区安全")
        require(
            not self.active
            and now < self.expiry
            and body["id"] == self.folder.relative_to(root).as_posix(),
            "记录已变化或预检过期",
        )
        ready(self.ref, self.first)
        self.expiry = 0
        self.active = True
        self.deadline = now + self.startup_ms / 1000
        self.note = "正在准备真机复现"
        self.thread = threading.Thread(
            target=self.worker, args=(ready, mutex), daemon=False
        )
        self.thread.start()
        return dict(active=True, note=self.note)

    def worker(self, ready, mutex):
        child = None
        note = "未执行"

        def live():
            with mutex:
                require(time.monotonic() < self.deadline, "已停止或通信中断")
                ready(self.ref, None)

        try:
            start = time.monotonic()
            while time.monotonic() - start < LIMITS.wheeled.preflight_stable_ms / 1000:
                live()
                time.sleep(0.05)
            live()
            with mutex:
                ready(self.ref, self.first)
            self.note = "正在核实控制权和实机反馈"
            child = subprocess.Popen(
                [
                    sys.executable,
                    "-m", WORKER,
                    str(self.folder),
                    *(["--home"] if self.home else []),
                ],
                cwd=ROOT,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                text=True,
            )
            payload = dict(points=self.plan.points,offsets_ns=self.plan.offsets_ns) if self.plan.offsets_ns else self.plan.points
            if self.plan.poses:
                payload["poses"] = self.plan.poses
            child.stdin.write(json.dumps(payload) + "\n")
            child.stdin.flush()
            while child.poll() is None:
                live()
                child.stdin.write(".\n")
                child.stdin.flush()
                time.sleep(0.06)
            note = (
                "复现已结束，已释放控制"
                if child.returncode == 0
                else ("复现未完成，请检查设备。" + child.stdout.read()[-320:])
            )
        except Exception as e:
            note = "已中断，请检查实机状态。" + str(e)
        finally:
            if child:
                try:
                    child.stdin.close()
                except OSError:
                    pass
                child.wait()
            with mutex:
                self.note = note
                self.active = False
                self.deadline = 0


def fixed(ref, posture, joints, recent, first, now):
    wheel = LIMITS.wheeled
    require(
        all(recent[i] and now - recent[i][-1] < wheel.posture_age_ms / 1000 for i in (3, 4, 5, 6, 7, 14, 15)),
        "请等实机状态稳定后再点真机复现",
    )
    require(len(posture) == 3 and set(ref) == {3, 4, 5}, "固定姿态信息缺失")
    require(
        math.dist(posture[5][:2], ref[5][:2]) <= wheel.base_position_m
        and abs(math.remainder(posture[5][2] - ref[5][2], 2 * math.pi))
        <= math.radians(wheel.base_yaw_deg),
        "底盘与示教位置不符",
    )
    require(
        abs(posture[4][0] - ref[4][0]) <= wheel.lift_m
        and max(abs(x - y) for x, y in zip(posture[3], ref[3])) <= math.radians(wheel.head_deg),
        "升降或头部与示教位置不符",
    )
    if first:
        issues = []
        for i, j, label in ((6, 0, "左臂"), (14, 7, "右臂")):
            q = joints[i]
            if not q or q[-1][0] - q[0][0] <= wheel.joint_history_ms / 1000:
                issues.append(label + "反馈不足，请保持静止后重试")
                continue
            for k, goal in enumerate(first[j : j + 6]):
                require(
                    all(len(v) == 6 and math.isfinite(v[k]) for _, v in q),
                    label + "反馈无效",
                )
                if max(abs(v[k] - goal) for _, v in q) >= LIMITS.tracking.initial_rad:
                    issues.append(
                        f"{label} J{k + 1} 未稳定在起点（当前 {math.degrees(q[-1][1][k]):.2f}°，目标 {math.degrees(goal):.2f}°）"
                    )
        require(not issues, "；".join(issues) + "。请先核对起点，不会自动移动。")
