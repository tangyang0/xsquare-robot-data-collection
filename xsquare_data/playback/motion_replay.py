"""Follower joint feedback replay planner. The CLI is strictly offline."""

from pathlib import Path
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.site_config import robot_home
import argparse, csv, math, json, time, bisect
from dataclasses import dataclass

SIDES = ("left", "right")
DT = 0.05
INITIAL_TRACKING_RAD = LIMITS.tracking.initial_rad
FINAL_TRACKING_RAD = LIMITS.tracking.final_rad
TRACKING_RAD = LIMITS.tracking.moving_rad
VEL = (LIMITS.motion.joint_speed_rad_s,) * 6 + (LIMITS.motion.gripper_speed_rad_s,)
ACC = (LIMITS.motion.joint_accel_rad_s2,) * 6 + (LIMITS.motion.gripper_accel_rad_s2,)


class TrackingDeviation(ValueError):
    """Measured error from an acknowledged desktop target."""

    def __init__(self, message, axis, error):
        super().__init__(message)
        self.axis = axis
        self.error = error


@dataclass(frozen=True)
class Plan:
    points: tuple
    report: dict
    blocked: tuple
    # Empty only for fixed-period plans. Never reconstruct source deadlines
    # from rounded display times or a nominal controller frequency.
    offsets_ns: tuple = ()
    poses: tuple = ()


def require(condition, msg):
    if not condition:
        raise ValueError(msg)


def rows(folder, side, kind, info, m, *, stamps=None):
    k = side + "_" + kind
    names = info["joint_names"] if kind == "arm" else [side + "_arm_gripper"]
    expected = [side + "_arm_joint" + str(i) for i in range(1, 7)]
    require(info["joint_names"] == expected, "硬件关节名或顺序不匹配")
    p = folder / "follower" / (k + ".csv")
    require(p.resolve() == p, "拒绝指向外部的文件")
    a = []
    with p.open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            if m.get("alignment"):
                require(int(row["frame"]) == len(a) and row.get("valid","1") == "1" and row.get("quality") != "missing", k + " 对齐数据缺失")
            stamp = int(row["source_ns"])
            t = (stamp - m["time_origin_ns"]) / 1e9
            if stamps is not None:
                stamps.append(stamp)
            vals = tuple(float(row[n + "_position"]) for n in names)
            require(
                all(map(math.isfinite, vals)) and abs(t - float(row["time_s"])) < 1e-6,
                k + " 数值或时间异常",
            )
            if a:
                require(0 < t - a[-1][0] <= LIMITS.trajectory.max_gap_ms / 1000,
                        k + f" 时间回退或断流超过 {LIMITS.trajectory.max_gap_ms} ms")
            a.append((t, vals))
    require(len(a) == m["stats"][k]["count"] and len(a) > 1, k + " 样本数错误")
    require(
        0 <= a[0][0] < LIMITS.trajectory.edge_gap_ms / 1000 and abs(a[-1][0] - m["seconds"]) < LIMITS.trajectory.edge_gap_ms / 1000, k + " 首尾缺失"
    )
    return a


def sample(a, t):
    i = min(len(a) - 1, max(1, bisect.bisect_left(a, (t,))))
    ta, x = a[i - 1]
    tb, y = a[i]
    r = (t - ta) / (tb - ta)
    return tuple(u + (v - u) * r for u, v in zip(x, y))


def limits(hw):
    lo = []
    hi = []
    for side in SIDES:
        a = hw["arms"][side]
        lo += a["lower"] + [a["gripper_closed_rad"]]
        hi += a["upper"] + [a["gripper_open_rad"]]
    require(
        len(lo) == len(hi) == 14
        and all(
            math.isfinite(l) and math.isfinite(h) and h > l for l, h in zip(lo, hi)
        ),
        "限位配置错误",
    )
    return lo, hi


def dynamics(hw):
    # Wheeled replay retains its controller-specific envelope.
    if not hw or "desktop_motion" not in hw:
        return VEL, ACC
    cfg = hw["desktop_motion"]
    speed, accel = cfg["joint_rad_s"], cfg["joint_rad_s2"]
    require(all(math.isfinite(x) and x > 0 for x in (speed, accel, cfg["tcp_mps"])),
            "桌面运动参数无效")
    # A desktop jaw has no task-specific replay speed. Leave room for a
    # settled encoder offset within one live tracking interval. Do not use
    # the URDF no-load motor maximum as a commanded speed.
    jaw_step = TRACKING_RAD - FINAL_TRACKING_RAD
    require(jaw_step > 0, "夹爪跟踪余量无效")
    return (speed,) * 6 + (jaw_step / DT,), (accel,) * 6 + ACC[6:]


def metrics(points, hw=None):
    velocity, acceleration = dynamics(hw)
    require(len(points) > 1, "轨迹过短")
    v = [0.0] * 14
    maxv = maxa = 0.0
    rv = ra = 0.0
    for i in range(1, len(points) + 1):
        for j in range(14):
            speed = (points[i][j] - points[i - 1][j]) / DT if i < len(points) else 0.0
            acc = abs(speed - v[j]) / DT
            v[j] = speed
            maxv = max(maxv, abs(speed))
            maxa = max(maxa, acc)
            rv = max(rv, abs(speed) / velocity[j % 7])
            ra = max(ra, acc / acceleration[j % 7])
    return maxv, maxa, rv, ra


def validate(points, hw):
    low, high = limits(hw)
    for p in points:
        require(
            len(p) == 14 and all(l <= x <= h for l, x, h in zip(low, p, high)),
            "轨迹超出关节或夹爪范围",
        )
    v, a, rv, ra = metrics(points, hw)
    require(rv <= 1.000001 and ra <= 1.000001, "轨迹速度或加速度越界")
    return v, a


def identical_head_duplicates(folder, m):
    """Only identical, stationary header duplicates may be informational."""
    k = "head_joint_states"
    info = m["stats"][k]
    p = folder / "robot/head.csv"
    if p.resolve() != p or info.get("backwards") or info.get("nonfinite_rows"):
        return False
    prev = None
    count = dups = 0
    ref = m["reference"]["3"]
    with p.open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            count += 1
            if m.get("alignment"):
                require(int(row["frame"]) == count - 1 and row.get("valid","1") == "1" and row.get("quality") != "missing", k + " 对齐数据缺失")
            stamp = int(row["source_ns"])
            row.pop("received_ns")
            for col, v in zip(
                ("head_pitch_joint_position", "head_yaw_joint_position"), ref
            ):
                if not abs(float(row[col]) - v) <= math.radians(LIMITS.wheeled.head_deg):
                    return False
            if prev:
                dt = stamp - prev[0]
                if not 0 <= dt <= LIMITS.trajectory.max_gap_ms * 1_000_000:
                    return False
                if dt == 0:
                    if row != prev[1]:
                        return False
                    dups += 1
            prev = (stamp, row)
    return count == info["count"] and dups > 0 and dups == info["duplicates"]


def retime(raw, source_step):
    """Uniform-grid adapter for offline users."""
    import numpy as np
    from .timing import fit
    times = np.arange(len(raw)) * source_step
    points, error, passes, chosen = fit(times, raw, DT, VEL, ACC)
    clock = np.interp(times, chosen, np.arange(len(points))*DT)
    return points, error, passes, list(zip(clock.tolist(), raw))


def plan_episode(folder, hw, *, tcp_positions=None, source_timed=False):
    folder = Path(folder).resolve()
    m = json.loads((folder / "episode.json").read_text())
    require(
        m["state"] == "saved" and math.isfinite(m["seconds"]) and m["seconds"] > 0, "无效记录或时长"
    )
    lo, hi = limits(hw)
    streams = []
    blocked = []
    ranges = []
    below = []
    advisory = []
    notes = []
    if m.get("synthetic"):
        blocked.append("离线演示数据不能用于真机复现")
    if m.get("recovered"):
        blocked.append("记录由异常中断恢复")
    for warning in m.get("warnings", []):
        if warning.startswith((
            "front_camera", "head_camera", "left_wrist_camera", "right_wrist_camera",
            "master_", "left_arm_pose ", "right_arm_pose ",
        )):
            advisory.append(warning)
            continue
        if (
            warning == "head_joint_states 时间戳重复或回退"
            and identical_head_duplicates(folder, m)
        ):
            advisory.append(warning)
            notes.append("已核对头部重复记录，数据一致且姿态稳定")
        else:
            blocked.append(warning)
    for key, st in m["stats"].items():
        if st["max_gap_ms"] > LIMITS.trajectory.max_gap_ms and (key.startswith("master_") or key.endswith("_camera")):
            advisory.append(key + f" 间隔超过 {LIMITS.trajectory.max_gap_ms} ms")
    if advisory:
        notes.extend(advisory)
    from .grid import camera_grid,align_targets
    # Aligned desktop actuator rows already carry the shared clock.
    motion_clock = source_timed and m.get("profile") == "desktop" and m.get("alignment")
    grid = [] if motion_clock else camera_grid(folder,m)
    clocks = [[] for _ in range(4)] if source_timed or grid else [None] * 4
    for s, side in enumerate(SIDES):
        params = hw["arms"][side]
        arm = rows(folder, side, "arm", params, m, stamps=clocks[2*s])
        grip = rows(folder, side, "gripper", params, m, stamps=clocks[2*s+1])
        ranges.append(
            max(math.degrees(max(v) - min(v)) for v in zip(*(x for t, x in arm)))
        )
        for t, x in arm:
            require(
                all(lo[7 * s + j] <= v <= hi[7 * s + j] for j, v in enumerate(x)),
                side + " 关节超限",
            )
        j = 7 * s + 6
        low = min(x[0] for t, x in grip)
        high = max(x[0] for t, x in grip)
        below.append([low, high])
        axis = "左" if s == 0 else "右"
        if high > hi[j]:
            at = max(grip, key=lambda row: row[1][0])[0]
            raise ValueError(f"{axis}夹爪 {at:.2f} 秒处为 {high:.4f} rad，超过硬件上限 {hi[j]:.4f} rad")
        if low < lo[j]:
            if lo[j] != 0 or low < -LIMITS.tracking.closed_gripper_bias_rad:
                raise ValueError(f"{axis}夹爪低于闭合反馈容差，最小 {low:.5f} rad")
            else:
                notes.append(f"{axis}夹爪闭合负反馈最小 {low:.5f} rad，指令下限为 0")
            if not grid:
                grip = [(t, (max(x[0], lo[j]),)) for t, x in grip]
        streams.extend((arm, grip))
    start = max(a[0][0] for a in streams)
    end = min(a[-1][0] for a in streams)
    require(end > start, "四路数据没有公共时间段")
    if motion_clock:
        from .grid import ticks, HZ
        grid = clocks[0]
        require(motion_clock["hz"] == HZ and motion_clock["frames"] == len(grid)
                and grid[0] == m["time_origin_ns"] and grid == ticks(grid[0],grid[-1])
                and all(t == grid for t in clocks[1:]), "四路运动时间轴不一致")
    if grid:
        offsets=tuple(t-grid[0] for t in grid)
        if motion_clock:
            points = tuple(a[1]+b[1]+c[1]+d[1] for a,b,c,d in zip(*streams,strict=True))
        else:
            points=align_targets(grid,clocks,streams,bool(m.get("alignment")))
        duration=offsets[-1]/1e9
        report=dict(notes=notes,advisories=advisory,samples=len(points),hz=30,
                    source_s=duration,duration_s=duration,retime_passes=0,
                    joint_span_deg=ranges,gripper_range_rad=below)
        if not m.get("alignment"):
            for stream,base in zip(streams,(0,6,7,13),strict=True):
                for j,column in enumerate(zip(*(q for _,q in stream))):
                    aligned=[row[base+j] for row in points]
                    if max(abs(min(column)-min(aligned)),abs(max(column)-max(aligned))) > LIMITS.extrema_rad[(base+j) % 7]:
                        blocked.append(f"30 Hz 对齐后第 {base+j+1} 轴极值偏差过大")
        # Direct desktop rows already handled encoder bias at input.
        # Only interpolated streams may still need closed-position normalization.
        if not motion_clock:
            points = tuple(q[:6] + (max(lo[6], q[6]),) + q[7:13]
                           + (max(lo[13], q[13]),) for q in points)
        return Plan(points,report,tuple(blocked),offsets)
    if source_timed:
        require(m.get("profile") == "desktop" and "desktop_motion" in hw,
                "原始时间戳复现仅适用于桌面双臂")
        require(all(c == clocks[0] for c in clocks[1:]), "双臂与夹爪原始时间戳不一致")
        offsets = tuple(t - clocks[0][0] for t in clocks[0])
        points = tuple(sum((q for _, q in group), ()) for group in zip(*streams, strict=True))
        duration = offsets[-1] / 1e9
        report = dict(notes=notes, advisories=advisory, samples=len(points),
                      source_s=duration, duration_s=duration, retime_passes=0,
                      joint_span_deg=ranges, gripper_range_rad=below)
        return Plan(points, report, tuple(blocked), offsets)

    from .timing import align, fit
    source, raw = align(streams, start, end)
    points, point_errors, passes, _ = fit(
        source, raw, DT, *dynamics(hw), tcp_positions,
        hw.get("desktop_motion", {}).get("tcp_mps"))
    deviations = []
    for j in range(14):
        orig = [q[j] for q in raw]
        out = [q[j] for q in points]
        delta = max(abs(min(orig) - min(out)), abs(max(orig) - max(out)))
        deviations.append(float(delta))
        if delta > LIMITS.extrema_rad[j % 7]:
            axis = ("左" if j < 7 else "右") + (
                "夹爪" if j % 7 == 6 else "臂 J" + str(j % 7 + 1)
            )
            blocked.append(f"复现采样后{axis}极值偏差 {delta:.3f} rad，超出阈值")
    v, acc = validate(points, hw)
    report = dict(
        notes=notes,
        advisories=advisory,
        retime_passes=passes,
        point_errors_rad=point_errors,
        samples=len(points),
        duration_s=round((len(points) - 1) * DT, 3),
        source_s=round(end - start, 3),
        joint_span_deg=ranges,
        gripper_range_rad=below,
        extrema_deviation_rad=deviations,
        peak_rad_s=v,
        peak_rad_s2=acc,
    )
    return Plan(tuple(points), report, tuple(blocked))


def read_step(io, previous, first):
    # The desktop stream checks every feedback sample against the actual
    # publication. Reuse that check only for the very same target.
    reader = getattr(type(io), "read_published", None)
    if not first and reader is not None:
        feedback = reader(io, previous)
        if feedback is not None:
            return feedback
    feedback = io.read()
    limit = INITIAL_TRACKING_RAD if first else TRACKING_RAD
    require(
        len(feedback) == len(previous) == 14
        and all(abs(x - y) <= limit for x, y in zip(feedback, previous)),
        "起点不符或跟踪偏差过大",
    )
    return feedback


def run(plan, io, clock=time.monotonic, sleep=time.sleep, *, on_deviation=None):
    require(not plan.offsets_ns, "原始时间戳轨迹不能用固定周期执行")
    require(not plan.blocked or type(io) is Mirror, "存在未解决的轨迹告警，禁止下发")
    validate(plan.points, io.hardware)
    io.ready()
    prev = plan.points[0]
    due = clock()
    try:
        for k, q in enumerate(plan.points):
            sleep(max(0, due - clock()))
            io.check()
            feedback = read_step(io, prev, first=k == 0)
            require(clock() - due < LIMITS.timeouts_ms.publish / 1000, "控制周期超时")
            if k == plan.report.get("approach_steps") and hasattr(io, "confirm_arrival"):
                # At rest, the approach is complete. Exclude only this explicit
                # revalidation pause from the clock, never a missed servo cycle.
                io.confirm_arrival(feedback)
                io.check()
            issued = clock()
            io.write(q)
            # If a response ran long, never submit catch-up points in a burst.
            due = max(issued + DT, clock())
            prev = q
        sleep(DT)
        io.check()
        feedback = io.read()
        require(
            len(feedback) == 14
            and all(abs(x - y) <= FINAL_TRACKING_RAD for x, y in zip(feedback, prev)),
            "终点跟踪偏差过大",
        )
    except TrackingDeviation as exc:
        if on_deviation is not None:
            on_deviation(io, exc)
        io.abort()
        raise
    except BaseException:
        io.abort()
        raise


class Mirror:
    def __init__(self, hw, first):
        self.hardware = hw
        self.pos = first
        self.written = 0
        self.stopped = False

    def ready(self):
        pass

    def check(self):
        require(not self.stopped, "停止")

    def read(self):
        return self.pos

    def write(self, q):
        self.written += 1
        self.pos = q

    def abort(self):
        self.stopped = True


def simulate(plan, hw):
    if plan.offsets_ns:
        from xsquare_data.wheeled.grid import validate_grid
        v,a=validate_grid(plan,hw)
        return dict(**plan.report,simulated_steps=len(plan.points),peak_rad_s=v,peak_rad_s2=a,hardware_blockers=list(plan.blocked),physical_commands=0)
    io = Mirror(hw, plan.points[0])
    now = [0.0]

    def sleep(s):
        now[0] += s

    run(plan, io, lambda: now[0], sleep)
    require(
        io.written == len(plan.points) and io.pos == plan.points[-1], "模拟终点错误"
    )
    return dict(
        **plan.report,
        simulated_steps=io.written,
        hardware_blockers=list(plan.blocked),
        physical_commands=0,
    )


def review(folder):
    profile = robot_home() / "config/wheeled.json"
    try:
        hw = json.loads(profile.read_text())
        plan = plan_episode(folder, hw)
        m = simulate(plan, hw)
        l, r = m["joint_span_deg"]
        return (
            f"从臂关节最大变化　左 {l:.2f}° ／ 右 {r:.2f}°。原始轨迹 {m['source_s']:.2f} s，模拟时长 {m['duration_s']:.2f} s，共 {m['simulated_steps']} 步。\n"
            + (" · ".join(plan.blocked) or "离线数值检查通过，未检查碰撞和抓取效果。")
            + "。真机复现需独立核验。"
        )
    except (ValueError, KeyError, TypeError, OSError, OverflowError) as e:
        return "未通过离线检查，未执行动作。" + str(e)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Offline only")
    parser.add_argument("folder", type=Path)
    parser.add_argument(
        "--profile",
        type=Path,
        default=robot_home() / "config/wheeled.json",
    )
    a = parser.parse_args()
    profile = json.loads(a.profile.read_text())
    print(
        json.dumps(
            simulate(plan_episode(a.folder, profile), profile),
            ensure_ascii=False,
            indent=2,
        )
    )
