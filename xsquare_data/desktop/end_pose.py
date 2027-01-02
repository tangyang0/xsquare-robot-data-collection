"""Native desktop dispatcher pose replay. The recorded joints remain the audit reference."""

from xsquare_data.playback.poses import attach_poses
from xsquare_data.playback.replay_limits import LIMITS


class PoseSender:
    """SDK selects the mode once. The isolated vendor instance supplies the frames."""

    def __init__(self, io, plan):
        self.io = io
        self.dispatcher = io.dispatcher

    def activate(self):
        io = self.io
        io.check()
        io.progress("正在切换原厂末端位姿控制")
        mode = io.sdk.message("xr.sdk.ManipulatorControlModeParam", mode="MANIPULATOR_END_POSE")
        result = io.sdk.call("RobotControl", "SetManipulatorControlMode", "xr.sdk.ExecutionResult",
                             mode, timeout=LIMITS.timeouts_ms.switch_mode / 1000)
        io.session.check_result(result, "SetManipulatorControlMode")
        io.four.activate_pose()
        io.check()
        self.dispatcher.start()
        io.check()

    def send(self, index, expires):
        from .source_replay import NextTargetPending
        try:
            values = self.dispatcher.take(index, expires)
        except (TimeoutError, ValueError) as exc:
            raise NextTargetPending(f"末端第 {index+1} 帧未下发 · {exc}") from exc
        self.io.check()
        return self.io.four.send(values, self.io, expires=expires)
