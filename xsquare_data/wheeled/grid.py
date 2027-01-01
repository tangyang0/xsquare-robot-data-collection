"""Wheeled replay on a 30 Hz absolute clock, without resampling or retiming."""

import time

from xsquare_data.playback.grid import HZ, NS
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.playback.motion_replay import (
    ACC,
    FINAL_TRACKING_RAD,
    INITIAL_TRACKING_RAD,
    TRACKING_RAD,
    VEL,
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
    """Check geometry and dynamics only. Callers separately gate plan.blocked."""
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
            require(abs(v) <= VEL[j % 7] * 1.000001, f"第 {i + 1} 帧速度越界")
            require(
                abs(v - velocity[j]) <= ACC[j % 7] * dt * 1.000001,
                f"第 {i + 1} 帧加速度越界",
            )
            peak_v = max(peak_v, abs(v))
            peak_a = max(peak_a, abs(v - velocity[j]) / dt)
            velocity[j] = v
    require(
        all(abs(v) <= ACC[j % 7] * dt * 1.000001 for j, v in enumerate(velocity)),
        "终点减速越界",
    )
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
    prev = plan.points[0]
    start = time.monotonic_ns()
    try:
        for k, (offset, q) in enumerate(zip(plan.offsets_ns, plan.points, strict=True)):
            due = start + offset
            while (remaining := due - time.monotonic_ns()) > 0:
                time.sleep(remaining / 1e9)
            step = offset - plan.offsets_ns[k - 1] if k else plan.offsets_ns[1]
            # Bound the entire feedback + four-RPC transaction within the configured frame budget.
            io.deadline_ns = due + step * LIMITS.wheeled.frame_budget_pct // 100
            require(time.monotonic_ns() < io.deadline_ns, "控制周期超时")
            check_feedback(
                io,
                prev,
                TRACKING_RAD if k else INITIAL_TRACKING_RAD,
                "起点不符或跟踪偏差过大",
            )
            # Reserve a fixed phase for writes so feedback jitter does not
            # accumulate or bunch consecutive targets. Fail on missed slots.
            send_at = due + step * LIMITS.wheeled.send_phase_pct // 100
            while (remaining := send_at - time.monotonic_ns()) > 0:
                time.sleep(remaining / 1e9)
            io.check()
            require(time.monotonic_ns() < send_at + LIMITS.wheeled.send_tolerance_ms * 1_000_000,
                    "控制周期超时")
            io.write(q)
            require(time.monotonic_ns() < io.deadline_ns, "控制指令超时")
            prev = q
        io.deadline_ns = None
        time.sleep(step / 1e9)
        check_feedback(io, prev, FINAL_TRACKING_RAD, "终点跟踪偏差过大")
        io.check()
    except BaseException:
        io.abort()
        raise
