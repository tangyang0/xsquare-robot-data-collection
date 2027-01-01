"""Select shared replay timestamps. Never average or filter recorded angles."""
from pathlib import Path
import struct
import subprocess

from xsquare_data.playback.replay_limits import LIMITS


def interpolate(t, source, values):
    import numpy as np
    return np.column_stack([np.interp(t, source, column) for column in values.T])


def align(streams, start, end):
    """Include every native timestamp in the overlap of the four channels."""
    import numpy as np
    channels = [(np.asarray([t for t, _ in rows]), np.asarray([q for _, q in rows]))
                for rows in streams]
    times = np.unique(np.concatenate([t for t, _ in channels]))
    times = times[(times >= start) & (times <= end)]
    q = np.hstack([interpolate(times, t, values) for t, values in channels])
    return times - start, q


def _indices(grid, q, tcp, period, speed, accel, reach):
    import numpy as np
    binary = Path(__file__).resolve().parents[2] / "bin/replay-clock"
    if not binary.is_file():
        raise ValueError("缺少 bin/replay-clock，请按部署说明构建复现计时程序")
    payload = (struct.pack("=idd", len(grid), period, reach)
               + speed.tobytes() + accel.tobytes()
               + np.column_stack((grid, q, tcp)).tobytes())
    result = subprocess.run([str(binary)], input=payload, capture_output=True, timeout=LIMITS.timeouts_ms.fit / 1000)
    if result.returncode:
        raise ValueError("无法在设备限位内复现原始轨迹，未发送运动指令")
    ids = np.frombuffer(result.stdout, dtype=np.int32)
    if (len(ids) < 2 or ids[0] != 0 or ids[-1] != len(grid)-1
            or np.any(np.diff(ids.astype(np.int64)) <= 0)
            or np.any(np.diff(grid[ids]) > period + 1e-10)):
        raise ValueError("复现时间序列无效")
    return ids


def fit(source, q, period, velocity, acceleration, tcp_positions=None, tcp_speed=None):
    """First try 1x. Only choose smaller source-time steps if 1x is infeasible."""
    import numpy as np
    source, q = np.asarray(source, dtype=float), np.asarray(q, dtype=float)
    if (q.shape != (len(source), 14) or len(q) < 2 or source[0] != 0
            or not np.isfinite(q).all() or not np.isfinite(source).all()
            or np.any(np.diff(source) <= 0)):
        raise ValueError("无效的双臂轨迹时间或数据")
    speed = np.tile(velocity, 2) * period
    accel = np.tile(acceleration, 2) * period**2
    reach = tcp_speed * period if tcp_positions else 0.
    def poses(values):
        if tcp_positions is None:
            return np.zeros((len(values), 6))
        result = tcp_positions(values)
        if result.shape != (len(values), 6) or not np.isfinite(result).all():
            raise ValueError("末端位姿无效")
        return result

    def valid(target, tcp):
        change = np.diff(target, axis=0, prepend=target[:1], append=target[-1:])
        return (np.all(abs(change) <= speed+1e-12)
                and np.all(abs(np.diff(change, axis=0)) <= accel+1e-12)
                and np.all(np.linalg.norm(np.diff(tcp, axis=0).reshape(-1,3), axis=1)
                           <= reach+1e-12))

    direct = np.arange(0, source[-1], period)
    direct = np.r_[direct[direct < source[-1]-1e-10], source[-1]]
    for attempt in range(2):
        if attempt == 0:
            chosen = direct
            target = interpolate(chosen, source, q)
            tcp = poses(target)
        else:
            # Insert candidates on the recorded line segments. Subdivision
            # also handles fast gripper changes between native samples.
            step_s = LIMITS.trajectory.fit_step_ms / 1000
            steps = np.maximum(1, np.ceil(abs(np.diff(q, axis=0)).max(axis=1) / LIMITS.trajectory.fit_step_rad))
            if steps.sum() + source[-1] / step_s > LIMITS.trajectory.fit_max_points:
                raise ValueError("复现记录超出单次规划容量")
            dense = np.interp(np.arange(steps.sum()+1), np.r_[0., steps.cumsum()], source)
            grid = np.unique(np.r_[dense, np.arange(0, source[-1], step_s), direct])
            values = interpolate(grid, source, q)
            xyz = poses(values)
            ids = _indices(grid, values, xyz, period, speed, accel, reach)
            chosen, target, tcp = grid[ids], values[ids], xyz[ids]
        error = abs(q - interpolate(source, chosen, target)).max(axis=0)
        if valid(target, tcp) and np.all(error <= np.tile(LIMITS.extrema_rad, 2)):
            return list(map(tuple, target.tolist())), error.tolist(), attempt, chosen
    raise ValueError("无法同时满足原始轨迹精度和设备速度要求，未执行复现")
