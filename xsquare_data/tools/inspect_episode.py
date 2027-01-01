"""Count rows and optionally verify all MP4 frames, without ROS."""

from pathlib import Path
import argparse, csv, json
from xsquare_data.recording.export_episode import verify_video

parser = argparse.ArgumentParser()
parser.add_argument("episode", type=Path)
parser.add_argument("--video", action="store_true", help="decode videos with FFmpeg")
args = parser.parse_args()
root = args.episode.resolve()
meta = json.loads((root / "episode.json").read_text())
print(meta["task"], meta["seconds"], "s", meta["state"], meta["warnings"])
for name, stats in meta["stats"].items():
    if not stats["count"]:
        print("Missing", name)
        continue
    info = meta["files"][name]
    path = root / info["csv"]
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = csv.DictReader(f)
        n = 0
        for row in rows:
            if None in row or None in row.values():
                raise ValueError(path)
            if "video" in info and int(row["frame"]) != n:
                raise ValueError(path)
            n += 1
    if n != stats["count"]:
        raise ValueError("Row count mismatch: " + str(path))
    if "video" in info:
        video = root / info["video"]
        if not video.is_file():
            raise FileNotFoundError(video)
        if args.video:
            verify_video(video, n)
    print(info["csv"], n, stats["hz"], "Hz")
