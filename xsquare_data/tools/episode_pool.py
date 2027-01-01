"""Bounded, ordered episode preparation. The consumer alone commits results."""
import errno
import multiprocessing
import sys
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool


def resource_error(exc):
    return (isinstance(exc, (BrokenProcessPool, MemoryError))
            or getattr(exc, "errno", None) in {errno.EAGAIN, errno.ENOMEM, errno.EMFILE, errno.ENFILE}
            or isinstance(exc, RuntimeError) and any(s in str(exc).lower() for s in (
                "can't start new thread", "resource temporarily unavailable", "cannot allocate memory")))


def ordered_results(prepare, jobs):
    cursor = 0
    for workers in (4, 2):
        try:
            with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context("spawn")) as pool:
                pending = {}
                submitted = cursor
                while cursor < len(jobs):
                    while submitted < min(len(jobs), cursor + workers):
                        pending[submitted] = pool.submit(prepare, jobs[submitted])
                        submitted += 1
                    result = pending.pop(cursor).result()
                    cursor += 1
                    yield result
            return
        except Exception as exc:
            if workers == 2 or not resource_error(exc):
                raise
            print(f"LeRobot 4 进程不可用，改用 2 进程，从第 {cursor+1} 条继续 ({exc})",
                  file=sys.stderr, flush=True)
