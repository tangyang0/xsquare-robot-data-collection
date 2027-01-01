"""Read-only ROS capture and concurrent encode test in an isolated directory."""

from xsquare_data.recording import recorder as r
import time
import json
import tempfile
from pathlib import Path

with tempfile.TemporaryDirectory(dir=Path.cwd()) as d:
    r.root = Path(d)
    for i in range(12):
        a = r.request(dict(cmd="status"))
        if not a["issues"] and i >= 5:
            break
        time.sleep(1)
    print(a["issues"], a["hz"][:3])
    for sec, cmd in [(1, "discard"), (12, "save"), (14, "save")]:
        with r.mutex:
            r.begin("storage-only test")
        id = r.folder.name
        for _ in range(sec):
            time.sleep(1)
            a = r.request(dict(cmd="status"))
        a = r.request(dict(cmd=cmd, episode=id))
        print(cmd, a["count"], a["exporting"], a["hz"][:3])
    while r.pending:
        time.sleep(0.5)
    assert not r.failures, r.failures
    episodes = sorted(r.root.glob("*/*/episode_*/episode.json"))
    assert len(episodes) == 2
    for p in episodes:
        m = json.loads(p.read_text())
        print(
            p,
            m["warnings"],
            len(m["files"]),
            [
                m["stats"][k]["hz"]
                for k in ("head_camera", "left_wrist_camera", "right_wrist_camera")
            ],
        )
        assert len(m["files"]) == 22 and not list(p.parent.glob("*.sqlite"))
