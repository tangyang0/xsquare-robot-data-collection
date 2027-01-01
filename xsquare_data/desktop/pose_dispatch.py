"""Run one vendor queue per replay, isolated from the robot's ROS graph."""
import json
import math
import os
import select
import subprocess
import time
import uuid

from xsquare_data.paths import ROS
from xsquare_data.playback.grid import ticks
from xsquare_data.playback.motion_replay import require
from xsquare_data.playback.replay_limits import LIMITS

READY = LIMITS.timeouts_ms.four_ready / 1000


def rows(plan):
    require(tuple(ticks(0, plan.offsets_ns[-1])) == plan.offsets_ns, "需要原始 30 Hz 时间轴")
    return [(dt, list(left) + [q[6]] + list(right) + [q[13]])
            for dt, (left, right), q in zip(plan.offsets_ns, plan.poses, plan.points, strict=True)]


class Dispatcher:
    def __init__(self, plan, stack):
        self.rows = rows(plan)
        self.buffer = b""
        self.name = "xsquare-replay-" + uuid.uuid4().hex
        image = subprocess.check_output(
            ["docker", "inspect", "-f", "{{.Image}}", "desktop_client-robot_client-1"],
            text=True, timeout=READY).strip()
        self.p = subprocess.Popen([
            "docker", "run", "--pull=never", "--name", self.name, "--rm", "-i",
            "--network=none", "--ipc=private", "--cap-drop=ALL", "--security-opt=no-new-privileges",
            "--pids-limit=128", "-e", "ROS_DOMAIN_ID=87", "-e", "ROS_LOCALHOST_ONLY=1",
            "-e", f"READY_SECONDS={READY}", "--entrypoint=/bin/bash", image, "-c",
            'source /opt/xr/bot/setup.bash >/dev/null && exec python3 -u -c "$1"',
            "private-dispatch", (ROS / "pose_dispatch.py").read_text()],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        stack.callback(self.close)
        self.p.stdin.write(json.dumps(self.rows, allow_nan=False).encode()+b"\n")
        self.p.stdin.flush()
        require(self.line(time.monotonic_ns()+int(READY*1e9)) == b"ready", "原厂分发器未就绪")

    def line(self, deadline):
        while b"\n" not in self.buffer:
            remaining = (deadline-time.monotonic_ns())/1e9
            if remaining <= 0 or not select.select([self.p.stdout], [], [], remaining)[0]:
                raise TimeoutError("原厂末端分发器等待超时")
            data = os.read(self.p.stdout.fileno(), 65536)
            require(data, "原厂末端分发器退出")
            self.buffer += data
        line, _, self.buffer = self.buffer.partition(b"\n")
        return line

    def start(self):
        self.p.stdin.write(b"go\n")
        self.p.stdin.flush()
        # Buffer only in the disconnected container/host. Its scheduler can
        # slip under load. The live ROS writer still gets one expiring frame.
        until = time.monotonic_ns()+int(READY*1e9)
        self.prefetch = [self.line(until) for _ in range(min(len(self.rows), 16))]

    def take(self, index, expires):
        line = self.prefetch[index] if index < len(self.prefetch) else self.line(expires)
        seq, _, values = json.loads(line)
        expected = self.rows[index][1]
        require(seq == index and len(values) == 16 and
                all(math.isclose(a,b,abs_tol=1e-9) for a,b in zip(values,expected)),
                f"分发器第 {index+1} 帧与记录不一致")
        now = time.monotonic_ns()
        if now >= expires:
            raise TimeoutError("原厂末端分发帧已过期")
        return values

    def close(self):
        try:
            self.p.stdin.close()
        except BrokenPipeError:
            pass
        self.p.stdout.close()
        try:
            self.p.wait(timeout=LIMITS.timeouts_ms.four_close/1000)
        except subprocess.TimeoutExpired:
            subprocess.run(["docker", "rm", "-f", self.name], timeout=READY, check=False)
            self.p.wait(timeout=READY)
