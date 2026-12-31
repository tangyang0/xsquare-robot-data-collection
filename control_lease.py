"""Machine-side exclusive reservation using the console's existing kernel lock."""

import fcntl, math, os, subprocess, threading, time
from pathlib import Path
from site_config import console_path


def holder(fd):
    info = os.fstat(fd)
    target = (os.major(info.st_dev), os.minor(info.st_dev), info.st_ino)
    for line in Path("/proc/locks").read_text().splitlines():
        p = line.split()
        if len(p) < 6 or p[1] != "FLOCK" or p[3] != "WRITE":
            continue
        a, b, c = p[5].split(":")
        if (int(a, 16), int(b, 16), int(c)) == target:
            return int(p[4])
    return None


def recycle_console(fd):
    # Only restart the specific same-user UI service holding THIS inode.
    # A PID string left inside the lock file is never trusted.
    unit = "quanta-console.service"
    pid = holder(fd)
    if not pid or pid <= 1 or pid == os.getpid():
        return False
    owner = Path("/proc") / str(pid)
    if owner.stat().st_uid != os.getuid():
        return False
    if (owner / "cwd").resolve() != (console_path()).resolve():
        return False
    args = ["systemctl", "--user"]
    status = subprocess.run(
        args + ["show", unit, "-p", "MainPID", "--value"],
        timeout=2,
        capture_output=True,
        text=True,
        check=True,
    )
    if status.stdout.strip() != str(pid) or holder(fd) != pid:
        return False
    subprocess.run(args + ["restart", "--no-block", unit], timeout=2, check=True)
    return True


def stationary(history, now):
    for key, n in ((6, 6), (14, 6), (3, 2), (4, 1), (5, 3), (7, 1), (15, 1)):
        h = history.get(key)
        if not h or now - h[-1][0] > 0.16 or h[-1][0] - h[0][0] < 0.25:
            return False
        for _, row in h:
            if len(row) != n or not all(map(math.isfinite, row)):
                return False
        limit = 0.0015 if key in (4, 5) else 0.008
        if any(max(axis) - min(axis) > limit for axis in zip(*(v for _, v in h))):
            return False
    return True


class Lease:
    def __init__(self, path=None):
        self.path = path or Path.home() / ".dreamlabs/arms.lock"
        self.f = None
        self.mode = ""
        self.lock = threading.RLock()
        self.serial = 0

    def release(self, serial=None):
        with self.lock:
            if serial is not None and serial != self.serial:
                return
            self.serial += 1
            if self.f:
                self.f.close()
            self.f = None
            self.mode = ""

    def renew(self, mode, ttl=60):
        with self.lock:
            if not self.f:
                raise ValueError("独占控制锁已失效")
            self.serial += 1
            self.mode = mode
            self.until = time.monotonic() + ttl
            timer = threading.Timer(ttl, self.release, (self.serial,))
            timer.daemon = True
            timer.start()

    def acquire(self):
        with self.lock:
            if self.f:
                self.renew("pending", 25)
                return
            self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            f = self.path.open("a+")
            try:
                try:
                    fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    if not recycle_console(f.fileno()):
                        raise ValueError(
                            "其他活进程仍持有独占锁，未接管。不会强杀未知程序"
                        )
                    end = time.monotonic() + 6
                    while True:
                        try:
                            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                            break
                        except BlockingIOError:
                            if time.monotonic() >= end:
                                raise ValueError("原控制服务未释放内核锁，未接管")
                            time.sleep(0.08)
                if os.fstat(f.fileno()).st_ino != self.path.stat().st_ino:
                    raise ValueError("控制锁变化")
                f.seek(0)
                f.truncate()
                f.write(f"{os.getpid()} quanta capture reservation\n")
                f.flush()
                self.f = f
                self.renew("pending", 25)
            except BaseException:
                f.close()
                self.f = None
                self.mode = ""
                raise
