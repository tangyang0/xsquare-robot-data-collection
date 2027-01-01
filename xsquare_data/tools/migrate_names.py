"""Idempotent metadata-only update. Keep all media and ROS paths unchanged."""

from pathlib import Path
import sys, json, csv, math
from xsquare_data.recording.topics import canonical
from xsquare_data.recording.export_episode import atomic_json


def audit(m, folder):
    arrivals = {}
    warnings = set(m.get("warnings", []))
    for key, v in m["stats"].items():
        if not v["count"]:
            warnings.add(key + " 无数据")
            continue
        info = m["files"][key]
        source = []
        received = []
        nonfinite = 0
        with (folder / info["csv"]).open(encoding="utf-8-sig", newline="") as f:
            for j, r in enumerate(csv.DictReader(f)):
                if "video" in info and int(r["frame"]) != j:
                    raise ValueError("Frame index mismatch")
                source.append(int(r["source_ns"]))
                received.append(int(r["received_ns"]))
                if any(
                    not math.isfinite(float(x))
                    for k, x in r.items()
                    if k not in ("frame_id", "child_frame_id", "format") and x
                ):
                    nonfinite += 1
        if (
            len(source) != v["count"]
            or source[0] != v["first_ns"]
            or source[-1] != v["last_ns"]
        ):
            raise ValueError("Sample range mismatch")
        arrivals[key] = (received[0], received[-1])
        v.update(
            duplicates=sum(x == y for x, y in zip(source, source[1:])),
            backwards=sum(y < x for x, y in zip(source, source[1:])),
            nonfinite_rows=nonfinite,
            max_receive_gap_ms=round(
                max([0] + [b - a for a, b in zip(received, received[1:])]) / 1e6, 3
            ),
        )
        if v["duplicates"] or v["backwards"]:
            warnings.add(key + " 时间戳重复或回退")
        if nonfinite:
            warnings.add(key + " 含非有限值")
    for k, (a, b) in arrivals.items():
        v = m["stats"][k]
        v.update(
            start_lag_ms=round((a - min(x[0] for x in arrivals.values())) / 1e6, 3),
            end_lag_ms=round((max(x[1] for x in arrivals.values()) - b) / 1e6, 3),
        )
        if max(v["max_receive_gap_ms"], v["start_lag_ms"], v["end_lag_ms"]) > 250:
            warnings.add(k + " 接收中断或首尾缺失超过250毫秒")
    m["warnings"] = sorted(warnings)


def migrate(root, backups):
    for path in sorted(root.glob("20??????_??????_????/episode_*/episode.json")):
        original = json.loads(path.read_text())
        if original.get("state") != "saved":
            continue
        new = canonical(json.loads(json.dumps(original)))
        audit(new, path.parent)
        if json.loads(json.dumps(new)) == original:
            continue
        backup = backups / path.relative_to(root)
        backup.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        if not backup.exists():
            atomic_json(backup, original)
        atomic_json(path, new)
        print("Updated", path)


if __name__ == "__main__":
    migrate(Path(sys.argv[1]), Path(sys.argv[2]))
