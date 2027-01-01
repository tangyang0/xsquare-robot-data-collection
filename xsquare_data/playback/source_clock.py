"""Source-timed dual-arm transport test. Local socket pair only, no SDK."""
import argparse
import csv
import json
import math
import socket
import struct
import threading
import time
from pathlib import Path

FRAME = struct.Struct("!QQ14d")


def frames(folder):
    meta = json.loads((folder / "episode.json").read_text())
    stamps = None
    columns = []
    for side in ("left", "right"):
        for part in ("arm", "gripper"):
            name = side + "_" + part
            keys = ([f"{side}_arm_joint{i}_position" for i in range(1, 7)]
                    if part == "arm" else [side + "_arm_gripper_position"])
            with (folder / "follower" / (name + ".csv")).open(encoding="utf-8-sig") as f:
                rows = [(int(r["source_ns"]), tuple(float(r[k]) for k in keys))
                        for r in csv.DictReader(f)]
            times = [r[0] for r in rows]
            if len(times) < 2 or len(times) != meta["stats"][name]["count"]:
                raise ValueError("Missing samples: " + name)
            if stamps is not None and stamps != times:
                raise ValueError("Unsynchronised samples: " + name)
            stamps = times
            columns.append([r[1] for r in rows])
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("Source clock is not increasing")
    packets = []
    for i, stamp in enumerate(stamps):
        q = sum((c[i] for c in columns), ())
        if not all(map(math.isfinite, q)):
            raise ValueError("Invalid feedback")
        packets.append((stamp - stamps[0], FRAME.pack(i, stamp, *q)))
    return packets


def play(packets, emit, clock=time.monotonic_ns, wait=time.sleep):
    start = clock()
    for offset, packet in packets:
        remaining = start + offset - clock()
        while remaining > 0:
            wait(remaining / 1e9)
            remaining = start + offset - clock()
        emit(packet)
    return start


def benchmark(folder):
    packets = frames(folder)
    observed = []
    tx, rx = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    with tx, rx:
        tx.settimeout(2)
        rx.settimeout(2)
        def receive():
            for _, packet in packets:
                if rx.recv(FRAME.size + 1) != packet:
                    return
                observed.append(time.monotonic_ns())
        thread = threading.Thread(target=receive, daemon=True)
        thread.start()
        start = play(packets, tx.send)
        thread.join(3)
    if len(observed) != len(packets):
        raise RuntimeError("Incomplete or reordered stream")
    delay = sorted((t-start-p[0])/1e6 for t,p in zip(observed, packets))
    return dict(transport="local socketpair", physical_commands=0, frames=len(packets),
                source_s=packets[-1][0]/1e9, elapsed_s=(observed[-1]-start)/1e9,
                p99_ms=delay[int(.99*len(delay))], max_ms=delay[-1],
                late_over_5ms=sum(x>5 for x in delay))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    print(json.dumps(benchmark(parser.parse_args().folder)))
