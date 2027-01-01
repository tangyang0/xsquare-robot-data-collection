"""Source-time desktop replay. No resampling, time scaling, or queued catch-up."""

import json
import math
import subprocess
import time

from xsquare_data.paths import ROS
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.playback.motion_replay import (
    DT,
    FINAL_TRACKING_RAD,
    TRACKING_RAD,
    TrackingDeviation,
    require,
    run,
)

from .four_stream import tracking_error


def device_model(container):
    try:
        result = subprocess.run(
            [
                "docker",
                "exec",
                "-i",
                container,
                "bash",
                "-lc",
                "source /opt/xr/bot/setup.bash >/dev/null && exec python3 -",
            ],
            input=(ROS / "desktop_model.py").read_text(),
            text=True,
            capture_output=True,
            check=True,
            timeout=LIMITS.timeouts_ms.device_model / 1000,
        )
        return json.loads(result.stdout)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        raise ValueError("无法读取本机原厂 URDF 和 MoveIt 参数，未申请控制权") from exc


def parameters(plan, model):
    """Check requested setpoints against the installed model, never retime them.

    Divided differences describe the requested positions, not measured motor
    speed. Prefer a sustained violation over a noisy one-frame diagnostic.
    """
    import numpy as np

    require(
        not plan.blocked and len(plan.offsets_ns) == len(plan.points) >= 2,
        "原始轨迹不完整",
    )
    t = np.asarray(plan.offsets_ns, dtype=np.int64)
    q = np.asarray(plan.points, dtype=float)
    require(
        q.shape == (len(t), 14)
        and np.isfinite(q).all()
        and t[0] == 0
        and np.all(np.diff(t) > 0),
        "原始复现帧无效",
    )
    names, speeds, accelerations = [], [], []
    for side, label in (("left", "左"), ("right", "右")):
        for suffix in [f"joint{i}" for i in range(1, 7)] + ["gripper"]:
            key = f"{side}_arm_{suffix}"
            require(key in model, "缺少原厂模型参数 " + key)
            low, high, speed, acc = model[key]
            jaw = suffix == "gripper"
            require(
                all(math.isfinite(x) for x in (low, high, speed))
                and low < high
                and speed > 0
                and (
                    (jaw and acc is None)
                    or (acc is not None and math.isfinite(acc) and acc > 0)
                ),
                "原厂模型参数无效 " + key,
            )
            axis = q[:, len(names)]
            require(
                np.min(axis) >= low and np.max(axis) <= high, key + " 超出原厂位置范围"
            )
            names.append(label + ("夹爪" if jaw else "臂 J" + suffix[-1]))
            speeds.append(speed)
            accelerations.append(math.inf if acc is None else acc)

    return np.array(speeds), np.array(accelerations)


def validate_source(plan, model):
    import numpy as np

    speeds, accelerations = parameters(plan, model)
    t = np.asarray(plan.offsets_ns, dtype=np.int64)
    q = np.asarray(plan.points)
    names = [
        side + ("夹爪" if k == 6 else f"臂 J{k + 1}")
        for side in ("左", "右")
        for k in range(7)
    ]
    if plan.report.get("hz") == 30:
        from xsquare_data.playback.grid import ticks

        require(tuple(ticks(0, int(t[-1]))) == plan.offsets_ns, "30 Hz 帧时间异常")
    jumps = np.abs(np.diff(q, axis=0))
    adjacent_limit = LIMITS.trajectory.adjacent_target_rad
    if jumps.max() > adjacent_limit:
        i, j = np.unravel_index(jumps.argmax(), jumps.shape)
        raise ValueError(
            f"{names[j]} {t[i]/1e9:.3f}–{t[i+1]/1e9:.3f} 秒相邻目标变化 "
            f"{jumps[i,j]:.4f} rad，超过相邻目标变化上限 {adjacent_limit:g} rad，未下发"
        )

class NextTargetPending(ValueError):
    """Last command is confirmed, but the next one is not safe to send."""


class ReplayStopped(RuntimeError):
    """Observed rest after withholding the next target."""


def confirm_rest(io, *, deviation=None, clock=time.monotonic, sleep=time.sleep):
    # Never issue a new setpoint here. Only accept repeated fresh samples
    # from all four streams while the last confirmed command is tracked.
    goal = io.four.prev
    require(goal is not None and len(goal) == 14, "上次目标未确认")
    rest = LIMITS.rest
    deadline = clock() + rest.timeout_ms / 1000
    reason = "反馈样本不足"
    anchor = None
    previous = None
    while clock() < deadline:
        io.check()
        try:
            q = io.read()
        except TrackingDeviation as pending:
            # Last target may still be active. Only allow the original
            # error to converge, never count it as a stationary sample.
            if (deviation is None or pending.axis != deviation.axis
                    or pending.error * deviation.error <= 0
                    or abs(pending.error) > abs(deviation.error)):
                raise
            deviation = pending
            reason = str(pending)
        else:
            require(len(q) == 14, "停稳位置反馈不完整")
            deviation = None
        stamps = tuple(io.feedback_stamps)
        require(len(stamps) == 4 and all(0 <= time.time()-t < rest.feedback_age_ms / 1000 for t in stamps),
                "停稳反馈过期")
        if previous is not None:
            require(all(t >= old for t, old in zip(stamps, previous)), "反馈时间倒退")
        previous = stamps
        speeds = io.feedback_speeds
        require(len(speeds) == 14 and all(map(math.isfinite, speeds)), "停稳速度反馈不完整")
        def axis(j):
            return ("左" if j < 7 else "右") + ("夹爪" if j%7 == 6 else f"臂 J{j%7+1}")
        # The G1 can report one nonzero speed bin at rest.
        # Accept this single quantization bin only when the position also
        # stays within a single encoder tick across the entire sample window.
        def speed_ok(j, v):
            return abs(v) <= rest.speed_rad_s or (
                j in (6, 13)
                and abs(abs(v) - rest.gripper_zero_bin_rad_s) <= rest.gripper_bin_epsilon_rad_s
            )
        if deviation is not None:
            for j, v in enumerate(speeds):
                if not speed_ok(j, v) and (j != deviation.axis or v * deviation.error > 0):
                    raise deviation
            sleep(0.005)
            continue
        moving = next((j for j,v in enumerate(speeds) if not speed_ok(j,v)), None)
        if moving is not None:
            reason = f"{axis(moving)} 速度 {speeds[moving]:.5f} rad/s"
            anchor = None
        else:
            if anchor is None:
                anchor = list(q), list(q), stamps, clock()
            lo, hi, first, started = anchor
            for j,x in enumerate(q):
                lo[j], hi[j] = min(lo[j],x), max(hi[j],x)
                span = rest.gripper_span_rad if j in (6, 13) else rest.joint_span_rad
                if hi[j] - lo[j] > span:
                    reason = f"{axis(j)} 仍在变化，跨度 {hi[j]-lo[j]:.5f} rad"
                    anchor = None
                    break
            if (anchor is not None and clock() - started >= rest.stable_ms / 1000
                    and all(t - old >= rest.feedback_span_ms / 1000 for t, old in zip(stamps, first))):
                io.check()
                return
        sleep(0.005)
    raise ValueError("停发后未确认停稳，" + reason)


def play(plan, io, *, clock=time.monotonic_ns, sleep=time.sleep):
    """Use one absolute clock for all 14 axes. At most one packet in flight."""
    stream = io.four
    offsets, targets = plan.offsets_ns, plan.points
    grid = plan.report.get("hz") == 30
    sender = None
    if getattr(plan, "poses", ()):
        from .end_pose import PoseSender
        sender = PoseSender(io, plan)
        sender.activate()
    start = clock()
    stream.started = start / 1e9
    update = 0
    slip = 0
    # Only legacy recordings use a relative delay after a late write.
    budget_ns = LIMITS.timeouts_ms.publish * 1_000_000
    for k, (offset, q) in enumerate(zip(offsets, targets, strict=True)):
        due = start + offset if grid else start + offset + slip
        while (remaining := due - clock()) > 0:
            if grid and remaining > 5_000_000:
                sleep(0.005)
                io.check()
                io.read()
            else:
                sleep(remaining / 1e9)
        io.check()
        step = (
            offsets[k + 1] - offset if k + 1 < len(offsets) else offset - offsets[k - 1]
        )
        # A grid sample owns just its own slot. Never queue a missed frame.
        expires = due + (min(step, budget_ns) if grid else budget_ns)
        require(clock() < expires, f"第 {k + 1} 个目标已过期，停止复现")
        while True:
            measured = io.read()
            j = max(range(14), key=lambda i: abs(measured[i] - q[i]))
            if abs(measured[j] - q[j]) <= TRACKING_RAD:
                break
            if grid or clock() >= due + min(step, budget_ns):
                raise NextTargetPending(
                    f"第 {k + 1} 帧 {offset / 1e9:.3f} 秒未下发，"
                    + tracking_error(measured, q, j, io.ages[j])
                )
            sleep(0.001)
            io.check()
        published = (sender.send(k, expires) if sender else
                     stream.send(q, io, expires=expires))
        stream.prev = q
        ack = clock()
        # Only a delayed publication can shift the next command. Docker
        # returning the acknowledgement later cannot move the ROS timestamp.
        if not grid and published - due >= step // 2:
            slip += published - due
        if k == 0:
            first_publish = published
        # Pose ROS receipts carry the actual monotonic publication stamp.
        # FourStream already rejected late publication or missing receipt.
        # A delayed return may use part of the next slot, never extend it.
        if grid and k + 1 < len(offsets) and (published if sender else ack) >= start + offsets[k + 1]:
            raise NextTargetPending(f"第 {k + 1} 帧回执已跨帧，停止复现")
        if offset >= update:
            io.progress(f"真机复现中 · {offset / 1e9:.2f} / {offsets[-1] / 1e9:.2f} 秒")
            update = offset + 200_000_000
    if grid:
        elapsed = (published - first_publish) / 1e9
        event = "末端 ROS 发布" if sender else "发布"
        print(f"Replay {event} {len(targets)} 帧，首末间隔 {elapsed:.6f} 秒", flush=True)
        return elapsed
    return (ack - start) / 1e9


def stop_and_confirm(io, exc):
    """End this run without any additional setpoints or automatic resume."""
    try:
        print(f"Replay 停发 {exc}", flush=True)
        io.progress("已停发，正在确认双臂和夹爪停稳")
        if isinstance(exc, TrackingDeviation):
            confirm_rest(io, deviation=exc)
        else:
            confirm_rest(io)
    except BaseException:
        io.abort()
        raise
    raise ReplayStopped(f"已停止复现，反馈已停稳，未请求急停。{exc}") from exc


def execute(plan, io):
    require(io.approved_source is plan and not plan.blocked, "原始轨迹未完成路径检查")
    if io.program is not None:
        # Only the independent move to the first sample uses fixed-period IO.
        run(io.program, io, on_deviation=stop_and_confirm)
    else:
        io.ready()
    try:
        require(io.four is not None, "四路控制未就绪")
        io.check()
        elapsed = play(plan, io)
        time.sleep(DT)
        io.check()
        end = io.read()
        require(
            all(
                abs(x - y) <= FINAL_TRACKING_RAD
                for x, y in zip(end, plan.points[-1], strict=True)
            ),
            "终点跟踪偏差过大",
        )
        return elapsed
    except (NextTargetPending, TrackingDeviation) as exc:
        stop_and_confirm(io, exc)
    except BaseException:
        io.abort()
        raise
