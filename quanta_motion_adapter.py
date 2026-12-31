"""Quanta console job adapter. Used only in an explicitly authorized worker."""

import time
from motion_replay import SIDES, require, run, validate


class ConsoleAdapter:
    def __init__(self, control, token, job, interlock):
        self.control = control
        self.hardware = control.hardware
        self.token = token
        self.job = job
        self.interlock = interlock
        self.sent = False

    def check(self):
        c = self.control
        require(self.interlock() is True, "现场许可或独占条件失效")
        require(not self.job["stop"].is_set() and c.job is self.job, "任务已经停止")
        require(
            bool(self.token)
            and c.owner == self.token
            and time.monotonic() - c.last_lease < 5,
            "控制租约已失效",
        )
        require(
            not (c.estopped or c.fault or c.recovery_only or c.drive["active"]),
            "急停、故障或移动中",
        )

    def ready(self):
        self.check()
        self.control.require_arm_ready(1, SIDES)
        for side in SIDES:
            self.control.require_motion_controller(
                (side + "_gripper_controller",), side
            )

    def read(self):
        self.check()
        self.control.require_mode(1)
        feedback = []
        for side in SIDES:
            feedback.extend(self.control.joints(side))
            feedback.append(
                self.control.rpc(
                    side.title() + "GripperController/GetPosition", {}, 0.05
                )["position"]
            )
        return tuple(feedback)

    def write(self, q):
        deadline = time.monotonic() + 0.045
        for i, side in enumerate(SIDES):
            v = q[i * 7 : i * 7 + 7]
            for service, body in (
                ("ArmController/SetJointPositions", dict(positions=list(v[:6]))),
                ("GripperController/SetPosition", dict(position=v[6])),
            ):
                self.check()
                timeout = deadline - time.monotonic()
                require(timeout > 0, "控制指令超时")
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
    validate(plan.points, control.hardware)

    def worker(job):
        run(plan, ConsoleAdapter(control, token, job, interlock))

    return control.start_job("quanta-feedback-replay", worker)
