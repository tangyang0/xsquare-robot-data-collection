"""Single in-flight frame to the four active desktop impedance controllers."""

import json
import os
import select
import subprocess
import time

from xsquare_data.paths import ROS
from xsquare_data.playback.motion_replay import DT, TRACKING_RAD
from xsquare_data.playback.replay_limits import LIMITS

PERIOD = 1 / 200
STEPS = round(DT / PERIOD)


def worker_code():
    # Only include the passive status reader. No task operation service.
    watcher = (ROS / "desktop_teach.py").read_text()
    watcher = watcher[
        watcher.index("def watch_desktop(") : watcher.index("def main(action)")
    ]
    settings = (
        f"DISCOVERY_MS = {LIMITS.timeouts_ms.four_discovery}\n"
        f"STATUS_AGE_MS = {LIMITS.timeouts_ms.four_status_age}\n"
    )
    return settings + watcher + "\n" + (ROS / "desktop_four.py").read_text()


def tracking_error(actual, goal, index, age=None):
    label = ("左" if index < 7 else "右") + (
        "夹爪" if index % 7 == 6 else f"臂 J{index % 7 + 1}"
    )
    note = f"{label} 目标 {goal[index]:.4f}，反馈 {actual[index]:.4f}，偏差 {abs(actual[index] - goal[index]):.4f} rad"
    return note if age is None else f"{note}，反馈距今 {age * 1000:.1f} ms"


class FourStream:
    def __init__(self, container):
        self.p = subprocess.Popen(
            [
                "docker",
                "exec",
                "-i",
                container,
                "bash",
                "-lc",
                'source /opt/xr/bot/setup.bash >/dev/null && exec python3 -u -c "$1"',
                "desktop-four",
                worker_code(),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
        )
        self.seq = 0
        self.prev = None
        self.next_time = 0.0
        self.started = None

    def activate(self):
        if self.p.stdin.write(b"activate\n") != 9:
            raise RuntimeError("四路启动请求不完整")

    def activate_pose(self):
        command = b"activate_pose\n"
        if self.p.stdin.write(command) != len(command):
            raise RuntimeError("末端启动请求不完整")
        self.expect("pose_ready", LIMITS.timeouts_ms.four_ready / 1000)

    def close(self):
        try:
            self.p.stdin.close()
            try:
                self.p.wait(timeout=LIMITS.timeouts_ms.four_close / 1000)
            except subprocess.TimeoutExpired:
                self.p.terminate()
                self.p.wait(timeout=LIMITS.timeouts_ms.four_close / 1000)
        finally:
            self.p.stdout.close()

    def expect(self, token, timeout):
        if not select.select([self.p.stdout], [], [], timeout)[0]:
            if token == "pose_ready":
                raise TimeoutError("末端控制器切换确认超时，尚未发送首帧")
            raise TimeoutError(f"四路发布确认超时，帧 {self.seq}")
        value = self.p.stdout.readline(1024).decode().strip()
        if token.isdecimal():
            seq, _, stamp = value.partition(" ")
            if seq != token or not stamp.isdecimal():
                raise RuntimeError(value or "四路发布回执无效")
            return int(stamp)
        if value != token:
            raise RuntimeError(value or "四路控制进程断开")

    def send(self, q, io, *, expires=None):
        io.check()
        if expires is None:
            expires = time.monotonic_ns() + LIMITS.timeouts_ms.segment_publish * 1_000_000
        elif time.monotonic_ns() >= expires:
            raise TimeoutError("四路原始目标已过期，未下发")
        self.seq += 1
        data = (
            json.dumps([self.seq, expires, q], allow_nan=False)
            + "\n"
        ).encode()
        sent = time.monotonic_ns()
        io.sent = True
        if os.write(self.p.stdin.fileno(), data) != len(data):
            raise RuntimeError("四路目标写入不完整")
        published = self.expect(str(self.seq), LIMITS.timeouts_ms.receipt / 1000)
        received = time.monotonic_ns()
        if not sent <= published <= received:
            raise RuntimeError("四路回执时钟异常")
        if received - sent >= LIMITS.timeouts_ms.receipt * 1_000_000:
            raise TimeoutError(f"四路回执超时，指令 {self.seq}")
        if published >= expires:
            raise TimeoutError(f"四路实际发布超时，指令 {self.seq}，超出 {(published-expires)/1e6:.1f} ms")
        if received - sent >= 10_000_000:
            print(f"Replay {self.seq} 写入至发布 {(published-sent)/1e6:.1f} ms，回执 {(received-published)/1e6:.1f} ms", flush=True)
        return published

    def segment(self, goal, io):
        # The geometric segments were checked before SDK takeover. Do not
        # extrapolate, smooth or batch future movements into the container.
        origin = self.prev
        for k in range(1, 1 + (1 if origin is None else STEPS)):
            q = (
                goal
                if origin is None or k == STEPS
                else tuple(
                    a + (b - a) * k / STEPS for a, b in zip(origin, goal, strict=True)
                )
            )
            wait = self.next_time - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            if k > 1 and time.monotonic() - self.next_time > LIMITS.timeouts_ms.publish / 1000:
                raise TimeoutError("四路控制周期超时")
            io.check()
            if self.prev is not None:
                # Never let an actuator fall outside the original tracking
                # budget. Hold the last validated target while waiting for
                # a fresh sample; do not send a burst of delayed frames.
                deadline = time.monotonic() + LIMITS.timeouts_ms.segment_target / 1000
                while True:
                    measured = io.read()
                    # DesktopIO.read() already verifies all axes against
                    # the last publication. Only evaluate the next step here.
                    j = max(range(14), key=lambda i: abs(measured[i] - q[i]))
                    if abs(measured[j] - q[j]) <= TRACKING_RAD:
                        break
                    io.check()
                    if time.monotonic() >= deadline:
                        raise ValueError(
                            "未跟上下一目标 "
                            + tracking_error(measured, q, j, io.ages[j])
                        )
                    time.sleep(0.002)
            issued = time.monotonic()
            self.send(q, io)
            self.next_time = issued + PERIOD
            self.prev = q
