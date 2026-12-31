"""Follower joint feedback replay planner. The CLI is strictly offline."""

from pathlib import Path
from site_config import console_path
import argparse, csv, math, json, time, bisect
from dataclasses import dataclass

SIDES = ("left", "right")
DT = 0.05
VEL = (0.4,) * 6 + (0.45,)
ACC = (1.0,) * 6 + (1.5,)


@dataclass(frozen=True)
class Plan:
    points: tuple
    report: dict
    blocked: tuple


def require(condition, msg):
    if not condition:
        raise ValueError(msg)


def rows(folder, side, kind, info, m):
    k = side + "_" + kind
    names = info["joint_names"] if kind == "arm" else [side + "_arm_gripper"]
    expected = [side + "_arm_joint" + str(i) for i in range(1, 7)]
    require(info["joint_names"] == expected, "硬件关节名或顺序不匹配")
    p = folder / "follower" / (k + ".csv")
    require(p.resolve() == p, "拒绝指向外部的文件")
    a = []
    with p.open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            t = (int(row["source_ns"]) - m["time_origin_ns"]) / 1e9
            vals = tuple(float(row[n + "_position"]) for n in names)
            require(
                all(map(math.isfinite, vals)) and abs(t - float(row["time_s"])) < 1e-6,
                k + " 数值或时间异常",
            )
            if a:
                require(0 < t - a[-1][0] <= 0.1, k + " 时间回退或断流超过 100 ms")
            a.append((t, vals))
    require(len(a) == m["stats"][k]["count"] and len(a) > 1, k + " 样本数错误")
    require(
        0 <= a[0][0] < 0.12 and abs(a[-1][0] - m["seconds"]) < 0.12, k + " 首尾缺失"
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


def metrics(points):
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
            rv = max(rv, abs(speed) / VEL[j % 7])
            ra = max(ra, acc / ACC[j % 7])
    return maxv, maxa, rv, ra


def validate(points, hw):
    low, high = limits(hw)
    for p in points:
        require(
            len(p) == 14 and all(l <= x <= h for l, x, h in zip(low, p, high)),
            "轨迹超出关节或夹爪范围",
        )
    v, a, rv, ra = metrics(points)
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
            stamp = int(row["source_ns"])
            row.pop("received_ns")
            for col, v in zip(
                ("head_pitch_joint_position", "head_yaw_joint_position"), ref
            ):
                if not abs(float(row[col]) - v) <= math.radians(1):
                    return False
            if prev:
                dt = stamp - prev[0]
                if not 0 <= dt <= 100_000_000:
                    return False
                if dt == 0:
                    if row != prev[1]:
                        return False
                    dups += 1
            prev = (stamp, row)
    return count == info["count"] and dups > 0 and dups == info["duplicates"]


def retime(raw, source_step):
    """Dilate the common 14-axis clock near corners; never relax validation."""
    spans = [
        max(
            source_step,
            max(abs(a - b) / VEL[j % 7] for j, (a, b) in enumerate(zip(x, y))),
        )
        for x, y in zip(raw, raw[1:])
    ]
    bounds = [0.05 if j % 7 == 6 else 0.02 for j in range(14)]
    radius = 8
    for attempt in range(9):
        knots = [(0.0, raw[0])]
        for dt, q in zip(spans, raw[1:]):
            knots.append((knots[-1][0] + dt, q))
        require(knots[-1][0] < 3600, "重定时轨迹过长")
        path = [
            sample(knots, min(k * DT, knots[-1][0]))
            for k in range(math.ceil(knots[-1][0] / DT) + 1)
        ]
        pad = [raw[0]] * (2 * radius) + path + [raw[-1]] * (2 * radius)
        width = radius * 2 + 1
        points = [
            tuple(sum(v) / width for v in zip(*pad[k : k + width]))
            for k in range(len(pad) - width + 1)
        ]
        worst = [0.0] * 14
        dilation = [1.0] * len(spans)
        for i, (t, q) in enumerate(knots):
            u = t / DT + radius
            k = int(u)
            r = u - k
            err = 0.0
            for j, x in enumerate(q):
                diff = abs(x - ((1 - r) * points[k][j] + r * points[k + 1][j]))
                worst[j] = max(worst[j], diff)
                err = max(err, diff / bounds[j])
            if err > 0.80:
                for n in range(max(i - 25, 0), min(i + 25, len(spans))):
                    weight = max(
                        0.0, 1 - abs(t - (knots[n][0] + knots[n + 1][0]) / 2) / 0.8
                    )
                    dilation[n] = max(dilation[n], 1 + min(0.65, err - 0.73) * weight)
        if max(dilation) <= 1.00001 or attempt == 8:
            break
        spans = [a * b for a, b in zip(spans, dilation)]
    return points, worst, attempt, knots


def plan_episode(folder, hw):
    folder = Path(folder).resolve()
    m = json.loads((folder / "episode.json").read_text())
    require(
        m["state"] == "saved" and 0 < m["seconds"] <= 1800, "无效记录或超出离线检查时长"
    )
    lo, hi = limits(hw)
    streams = []
    blocked = []
    ranges = []
    below = []
    advisory = []
    notes = []
    if m.get("recovered"):
        blocked.append("记录由异常中断恢复")
    for warning in m.get("warnings", []):
        if (
            warning == "head_joint_states 时间戳重复或回退"
            and identical_head_duplicates(folder, m)
        ):
            advisory.append(warning)
            notes.append("已核对头部重复记录，数据一致且姿态稳定")
        else:
            blocked.append(warning)
    for key, st in m["stats"].items():
        if (
            st["max_gap_ms"] > 100
            and key
            in (
                "master_left_arm",
                "master_right_arm",
                "master_left_arm_pose",
                "master_right_arm_pose",
                "master_left_gripper",
                "master_right_gripper",
            )
            and st["max_gap_ms"] <= 200
            and st["count"] > 0
            and not st.get("backwards")
        ):
            advisory.append(key + " 间隔超过 100 ms")
    if any(x.startswith("master_") for x in advisory):
        notes.append("主臂间隔告警保留供复核，动作来源为从臂反馈")
    for s, side in enumerate(SIDES):
        params = hw["arms"][side]
        arm = rows(folder, side, "arm", params, m)
        grip = rows(folder, side, "gripper", params, m)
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
        require(high <= hi[j] and low >= lo[j] - 0.05, side + " 夹爪超出离线检查范围")
        if low < lo[j]:
            axis = "左" if s == 0 else "右"
            if lo[j] != 0 or low < -0.03:
                blocked.append(f"{axis}夹爪低于闭合反馈容差，最小 {low:.5f} rad")
            else:
                notes.append(f"{axis}夹爪闭合负反馈最小 {low:.5f} rad，指令下限为 0")
            grip = [(t, (max(x[0], lo[j]),)) for t, x in grip]
        streams.extend((arm, grip))
    start = max(a[0][0] for a in streams)
    end = min(a[-1][0] for a in streams)
    require(end - start > 0.2, "无足够的公共时间段")
    steps = math.ceil((end - start) / 0.008)
    raw = [
        sum((sample(a, start + (end - start) * i / steps) for a in streams), ())
        for i in range(steps + 1)
    ]
    step = (end - start) / steps
    points, point_errors, passes, knots = retime(raw, step)
    # Also validate every native in-window sample, not only the resampled grid.
    for channel, offset in zip(streams, (0, 6, 7, 13)):
        for ts, values in channel:
            if not start <= ts <= end:
                continue
            u = (ts - start) / step
            i = min(int(u), steps - 1)
            ratio = u - i
            v = (knots[i][0] + ratio * (knots[i + 1][0] - knots[i][0])) / DT + 8
            k = int(v)
            r = v - k
            for j, x in enumerate(values, offset):
                diff = abs(x - ((1 - r) * points[k][j] + r * points[k + 1][j]))
                point_errors[j] = max(point_errors[j], diff)
    for j, diff in enumerate(point_errors):
        if diff > (0.05 if j % 7 == 6 else 0.02):
            blocked.append(f"第 {j + 1} 轴局部轨迹偏差 {diff:.4f} rad")
    deviations = []
    for j in range(14):
        orig = [q[j] for q in raw]
        out = [q[j] for q in points]
        delta = max(abs(min(orig) - min(out)), abs(max(orig) - max(out)))
        deviations.append(delta)
        if delta > (0.05 if j % 7 == 6 else 0.02):
            axis = ("左" if j < 7 else "右") + (
                "夹爪" if j % 7 == 6 else "臂 J" + str(j % 7 + 1)
            )
            blocked.append(f"减速平滑后{axis}极值偏差 {delta:.3f} rad，超出阈值")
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


def run(plan, io, clock=time.monotonic, sleep=time.sleep):
    require(not plan.blocked or type(io) is Mirror, "存在未解决的轨迹告警，禁止下发")
    validate(plan.points, io.hardware)
    io.ready()
    prev = plan.points[0]
    start = clock()
    try:
        for k, q in enumerate(plan.points):
            due = start + k * DT
            sleep(max(0, due - clock()))
            io.check()
            feedback = io.read()
            require(
                len(feedback) == 14
                and all(
                    abs(x - y) <= (0.02 if not k else 0.06)
                    for x, y in zip(feedback, prev)
                ),
                "起点不符或跟踪偏差过大",
            )
            require(clock() - due < DT * 0.8, "控制周期超时")
            io.write(q)
            prev = q
        sleep(DT)
        io.check()
        feedback = io.read()
        require(
            len(feedback) == 14
            and all(abs(x - y) <= 0.03 for x, y in zip(feedback, prev)),
            "终点跟踪偏差过大",
        )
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
    profile = console_path() / "hardware.json"
    try:
        hw = json.loads(profile.read_text())
        plan = plan_episode(folder, hw)
        m = simulate(plan, hw)
        l, r = m["joint_span_deg"]
        return (
            f"从臂关节最大变化　左 {l:.2f}° ／ 右 {r:.2f}°。原始轨迹 {m['source_s']:.2f} s，限速后模拟 {m['duration_s']:.2f} s，共 {m['simulated_steps']} 步。\n"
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
        default=console_path() / "hardware.json",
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
