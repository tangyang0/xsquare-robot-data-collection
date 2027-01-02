"""Wheeled replay on a 30 Hz absolute clock, without resampling or retiming."""

import time

from xsquare_data.playback.grid import HZ, NS, check_adjacent, frame_deadline
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.playback.motion_replay import (
    FINAL_TRACKING_RAD,
    INITIAL_TRACKING_RAD,
    TRACKING_RAD,
    limits,
    require,
    validate,
)


def validate_plan(plan, hw):
    require(not plan.blocked, "有未解决的轨迹告警")
    if plan.offsets_ns == ():
        return validate(plan.points, hw)
    return validate_grid(plan, hw)


def validate_grid(plan, hw):
    """Check source targets and report descriptive finite differences. Callers separately gate plan.blocked."""
    stamps = plan.offsets_ns
    points = plan.points
    peak_v = peak_a = 0.0

    require(len(stamps) == len(points) >= 2, "30 Hz 时间轴与目标数量不符")
    low, high = limits(hw)
    velocity = [0.0] * 14
    for i, (stamp, q) in enumerate(zip(stamps, points)):
        # Integer rounding, including grids rebased on a later camera frame.
        require(
            type(stamp) is int
            and (i != 0 or stamp == 0)
            and abs(HZ * stamp - i * NS) < HZ,
            "轮式复现需要从零开始的 30 Hz 时间轴",
        )
        require(
            len(q) == 14 and all(l <= x <= h for l, x, h in zip(low, q, high)),
            "轨迹超出关节或夹爪范围",
        )
        if i == 0:
            continue
        dt = (stamp - stamps[i - 1]) / 1e9
        for j, x in enumerate(q):
            v = (x - points[i - 1][j]) / dt
            peak_v = max(peak_v, abs(v))
            peak_a = max(peak_a, abs(v - velocity[j]) / dt)
            velocity[j] = v
    check_adjacent(plan, LIMITS.trajectory.adjacent_target_rad)
    return peak_v, max(peak_a, max(map(abs, velocity)) / dt)


def check_feedback(io, target, tolerance, message):
    io.check()
    feedback = io.read()
    require(
        len(feedback) == 14
        and all(abs(x - y) <= tolerance for x, y in zip(feedback, target)),
        message,
    )


def run_grid(plan, io):
    validate_plan(plan, io.hardware)
    require(plan.offsets_ns, "缺少 30 Hz 时间轴")
    io.ready()
    try:
        check_feedback(io, plan.points[0], INITIAL_TRACKING_RAD, "起点不符")
        start = time.monotonic_ns()
        for k, (offset, q) in enumerate(zip(plan.offsets_ns, plan.points, strict=True)):
            due = start + offset
            io.deadline_ns = frame_deadline(plan.offsets_ns, k, due, LIMITS.timeouts_ms.publish)
            require(time.monotonic_ns() < io.deadline_ns, "控制周期超时")
            if k:
                # Read the next feedback shortly before the scheduled write so
                # variable read latency does not shift the publication clock.
                before = due - (offset - plan.offsets_ns[k - 1]) // 4
                while (remaining := before - time.monotonic_ns()) > 0:
                    time.sleep(remaining / 1e9)
                require(time.monotonic_ns() < io.deadline_ns, "控制周期超时")
                check_feedback(io, q, TRACKING_RAD, "跟踪偏差过大")
            while (remaining := due - time.monotonic_ns()) > 0:
                time.sleep(remaining / 1e9)
            io.check()
            require(time.monotonic_ns() < io.deadline_ns, "控制周期超时")
            if plan.poses:
                io.write(q, plan.poses[k])
            else:
                io.write(q)
            require(time.monotonic_ns() < io.deadline_ns, "控制指令超时")
        io.deadline_ns = None
        time.sleep((plan.offsets_ns[-1] - plan.offsets_ns[-2]) / 1e9)
        check_feedback(io, plan.points[-1], FINAL_TRACKING_RAD, "终点跟踪偏差过大")
        io.check()
    except BaseException:
        io.abort()
        raise
