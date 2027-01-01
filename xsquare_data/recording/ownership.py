"""Mutual exclusion with the console and replay, independent of the SDK."""

import fcntl
import os
from pathlib import Path


def claim():
    """Return the live lock file. The recording owns it until finish/discard."""
    try:
        from xsquare_robot.ownership import acquire, lock_path
    except ModuleNotFoundError as exc:
        if exc.name != "xsquare_robot":
            raise
        # Recording-only installations also coordinate with other local clients.
        def lock_path():
            return Path.home() / ".dreamlabs/arms.lock"

        def acquire(file):
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if not os.path.samestat(os.fstat(file.fileno()), lock_path().stat()):
                raise RuntimeError("控制锁已变化")

    path = lock_path()
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    handle = path.open("a+")
    try:
        acquire(handle)
    except BlockingIOError:
        handle.close()
        raise ValueError("设备已被其他控制会话占用，请先退出控制") from None
    except BaseException:
        handle.close()
        raise
    return handle
