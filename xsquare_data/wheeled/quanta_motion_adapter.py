"""Wheeled controller job adapter. Used only in an explicitly authorized worker."""

import time

from xsquare_data.playback.motion_replay import SIDES, require, run
from xsquare_data.playback.replay_limits import LIMITS

from .grid import run_grid


class ControllerAdapter:
    def __init__(self, control, token, job, interlock, *, pose=False):
        self.mode = 0 if pose else 1
        self.control = control
        self.hardware = control.hardware
        self.token = token
        self.job = job
        self.interlock = interlock
        self.sent = False
        self.deadline_ns = None

    def check(self):
        c = self.control
        require(self.interlock() is True, "现场许可或独占条件失效")
        require(not self.job["stop"].is_set() and c.job is self.job, "任务已经停止")
        require(
            bool(self.token)
            and c.owner == self.token
            and time.monotonic() - c.last_lease < LIMITS.wheeled.control_lease_ms / 1000,
            "控制租约已失效",
        )
        require(
            not (c.estopped or c.fault or c.recovery_only or c.drive["active"]),
            "急停、故障或移动中",
        )

    def ready(self):
        self.check()
        self.control.require_arm_ready(self.mode, SIDES)
        for side in SIDES:
            self.control.require_motion_controller(
                (side + "_gripper_controller",), side
            )

    def timeout(self, limit):
        if self.deadline_ns is not None:
            limit = min(limit, (self.deadline_ns - time.monotonic_ns()) / 1e9)
        require(limit > 0, "控制周期超时")
        return limit

    def read(self):
        self.check()
        self.control.require_mode(self.mode)
        feedback = []
        for side in SIDES:
            feedback.extend(self.control.joints(side))
            feedback.append(
                self.control.rpc(
                    side.title() + "GripperController/GetPosition", {}, self.timeout(LIMITS.wheeled.read_gripper_ms / 1000)
                )["position"]
            )
        return tuple(feedback)

    def write(self, q, poses=None):
        deadline = time.monotonic() + LIMITS.wheeled.write_ms / 1000
        for i, side in enumerate(SIDES):
            v = q[i * 7 : i * 7 + 7]
            if poses is not None:
                pose = poses[i]
                arm = ("ArmController/SetEndPose", {
                    "position": dict(zip("xyz", pose[:3], strict=True)),
                    "orientation": dict(zip("xyzw", pose[3:], strict=True)),
                })
            else:
                arm = ("ArmController/SetJointPositions", {"positions": list(v[:6])})
            for service, body in (
                arm,
                ("GripperController/SetPosition", {"position": v[6]}),
            ):
                self.check()
                timeout = self.timeout(deadline - time.monotonic())
                self.sent = True
                self.control.rpc(side.title() + service, body, timeout)

    def abort(self):
        self.job["stop"].set()
        if self.sent:
            self.control.cancel(emergency=True)


def submit(control, token, plan, interlock):
    """Only a local supervisor can supply a continuously monitored interlock.
    It must cover scene, collisions, operator presence, teleop/recording exclusion,
    stationary head/lift/base and hardware health. No web route invokes submit."""
    require(not plan.blocked, "有未解决的轨迹告警")
    require(
        bool(token) and token == control.owner and interlock() is True, "无现场许可"
    )
    # The worker validates before claiming. Both runners validate on entry.

    def worker(job):
        runner = run_grid if plan.offsets_ns else run
        runner(plan, ControllerAdapter(control, token, job, interlock, pose=bool(plan.poses)))

    return control.start_job("quanta-feedback-replay", worker)
