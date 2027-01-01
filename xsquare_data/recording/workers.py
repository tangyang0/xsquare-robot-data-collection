"""Separate capture writes and serial background exports from the web process."""

import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys

from xsquare_data.paths import ROOT


def command(role, *args):
    cmd = [sys.executable, "-m", "xsquare_data.recording.workers", role, *args]
    if sys.platform.startswith("linux") and shutil.which("ionice"):
        # Capture must keep up. Export and its FFmpeg children use idle I/O.
        priority = ["-c", "3"] if role == "export" else ["-c", "2", "-n", "5"]
        cmd = ["ionice", *priority, *cmd]
    return cmd


def configure(role):
    if hasattr(os, "sched_setaffinity"):
        value = os.environ.get(f"XSQUARE_{role.upper()}_CPUS")
        if value:
            allowed = os.sched_getaffinity(0)
            cpus = {int(x) for x in value.split(",")}
            if not cpus <= allowed:
                raise ValueError(f"{role} CPUs {value} outside allowed affinity")
            os.sched_setaffinity(0, cpus)
    if role == "export":
        os.nice(12)


class CaptureWriter:
    """Batch to a bounded socket. Never drop a packet on backpressure."""

    batch = 256 * 1024

    def __init__(self, path):
        self.path = path
        self.buffer = bytearray()
        self.size = 0
        self.closed = False
        self.error = None
        self.sock, child = socket.socketpair()
        try:
            with child, path.open("xb") as output:
                self.sock.settimeout(1.0)
                self.proc = subprocess.Popen(
                    command("writer"), cwd=ROOT, stdin=child, stdout=output
                )
        except BaseException:
            self.sock.close()
            raise

    def write(self, data):
        if self.closed or self.error:
            raise OSError(self.error or "录制写入进程已关闭")
        self.buffer.extend(data)
        self.size += len(data)
        if len(self.buffer) >= self.batch:
            self.flush()

    def flush(self):
        if self.error:
            raise OSError(self.error)
        try:
            if self.proc.poll() is not None:
                raise OSError("写入进程意外退出")
            if self.buffer:
                self.sock.sendall(self.buffer)
                self.buffer.clear()
        except OSError as exc:
            # A partial send must never be retried as a complete batch.
            self.error = f"采集写入失败，保留临时数据：{exc}"
            raise OSError(self.error) from exc

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.flush()
        finally:
            self.sock.close()
            try:
                self.proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
                raise OSError("写盘超时，保留临时数据") from None
        if self.proc.returncode or self.path.stat().st_size != self.size:
            raise OSError("写盘未完成，保留临时数据")


def export(tmp, dest, meta):
    result = subprocess.run(
        command("export", str(tmp.resolve()), str(dest.resolve())),
        input=json.dumps(meta), text=True, stderr=subprocess.PIPE, cwd=ROOT,
    )
    if result.returncode:
        raise RuntimeError(result.stderr[-600:] or f"导出进程异常退出 {result.returncode}")


def main():
    role = sys.argv[1]
    configure(role)
    if role == "writer":
        with os.fdopen(1, "wb", buffering=1024 * 1024, closefd=False) as output:
            while chunk := os.read(0, CaptureWriter.batch):
                output.write(chunk)
            output.flush()
            os.fsync(output.fileno())
    elif role == "export":
        from xsquare_data.recording.export_episode import convert, queued

        tmp, dest = map(Path, sys.argv[2:])
        meta = json.load(sys.stdin)
        convert(queued(tmp / "samples.tmp", meta.get("recovered", False)), meta, dest)
    else:
        raise ValueError(role)


if __name__ == "__main__":
    main()
