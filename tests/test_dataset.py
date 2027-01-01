import csv
import importlib.util
import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from xsquare_data.recording.export_episode import FFMPEG
from xsquare_data.tools.dataset import STREAMS, select, summary
from xsquare_data.tools.lerobot_export import cameras, export, prepare_episode


def fail_once_after_snapshot(job):
    retry = job[1].exists()
    result = prepare_episode(job)
    if job[1].name == "episode_000001" and not retry:
        raise MemoryError("simulated worker pressure")
    return result


class DatasetTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.output = self.root/"result"

    def record(self, day, task="sample switch", profile="desktop", missing=False):
        folder = self.root/day/task/"episode_000001"
        folder.mkdir(parents=True)
        files, stats = {}, {}
        for key in STREAMS + cameras(profile):
            camera = key.endswith("camera")
            cols = [] if camera else [f"{key}_{j}_position" for j in range(1 if key.endswith("gripper") else 6)]
            files[key] = {"csv":key+".csv"}
            if camera:
                files[key]["video"] = "clip.mp4"
            stats[key] = {"count":6, "missing":int(missing and key=="left_arm")}
            with (folder/files[key]["csv"]).open("w") as f:
                w = csv.writer(f)
                w.writerow(["frame","source_ns","quality",*cols])
                for i in range(6):
                    w.writerow([i, 1+(i*10**9+15)//30,
                                "missing" if i==0 and stats[key]["missing"] else "exact",
                                *([i+10*key.startswith("master_")]*len(cols))])
        (folder/"episode.json").write_text(json.dumps(dict(state="saved", task=task, profile=profile,
            seconds=5/30, stats=stats, files=files, time_origin_ns=1, alignment=dict(hz=30, frames=6))))
        return folder

    def test_stats(self):
        self.record("2027-01-01")
        bad = self.record("2027-01-02",missing=True)
        self.record("2027-01-03",profile="wheeled")
        self.record("2027-01-01","pick cube")
        items = select(self.root,"desktop","sample switch")
        g, = summary(items, {items[0][0]:True})
        self.assertEqual((g["count"],g["frames"],g["flagged"],g["labeled"],g["success_rate"]),(2,12,1,1,1))
        self.assertEqual(g["positions"]["left_arm.left_arm_0_position"]["samples"],11)
        self.assertAlmostEqual(g["positions"]["right_arm.right_arm_0_position"]["mean"],2.5)
        with self.assertRaisesRegex(ValueError,"left_arm"):
            export(items,self.output,"desktop")
        self.assertFalse(self.output.exists())
        self.assertEqual(len(select(self.root,"desktop","sample switch",
                                    exclude=[bad.relative_to(self.root).as_posix()])),1)

    def test_selection(self):
        a = self.record("2027-01-01").relative_to(self.root).as_posix()
        b = self.record("2027-01-01", "pick cube").relative_to(self.root).as_posix()
        self.record("2027-01-02", "other")
        self.record("2027-01-03", profile="wheeled")
        tasks = select(self.root, "desktop", ["sample switch", "pick cube"])
        self.assertEqual({x[0] for x in tasks}, {a, b})
        picked = select(self.root, "desktop", episodes=[a, b, a])
        self.assertEqual([x[0] for x in picked], [a, b])
        with self.assertRaisesRegex(ValueError, "不存在"):
            select(self.root, "desktop", episodes=[b, a+"9"])
        with self.assertRaisesRegex(ValueError, "没有符合"):
            select(self.root, "desktop", ["sample switch", "absent"])
        with self.assertRaises(ValueError):
            select(self.root, "desktop", episodes=[b], exclude=[b])

    def test_selection_file(self):
        from xsquare_data.tools.dataset import main
        a = self.record("2027-01-01").relative_to(self.root).as_posix()
        b = self.record("2027-01-02", "pick cube").relative_to(self.root).as_posix()
        pick = self.root / "selected.txt"
        pick.write_text(a+"\n\n"+b+"\n", encoding="utf-8-sig")
        with patch("sys.argv", ["dataset","export",str(self.root),"--profile","desktop",
                                "--episode", b, "--episode-list",str(pick),"--output",str(self.output)]), \
             patch("xsquare_data.tools.lerobot_export.export") as write:
            main()
        self.assertEqual([r[0] for r in write.call_args.args[0]], [b,a])

    @unittest.skipUnless(importlib.util.find_spec("lerobot"),"optional LeRobot dependency")
    def test_roundtrip(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        for day, task in (("2027-01-01","sample switch"),("2027-01-02","sample switch"),
                          ("2027-01-03","pick cube"),("2027-01-04","pick cube")):
            folder = self.record(day, task)
            subprocess.run([str(FFMPEG),"-loglevel","error","-f","lavfi","-i",
                            f"color=c={'red' if day.endswith('01') else 'blue'}:size=64x48:rate=30","-frames:v","6","-c:v","libx264",
                            str(folder/"clip.mp4")],check=True)
        items = select(self.root,"desktop","sample switch")
        export(items,self.output,"desktop")
        ds = LeRobotDataset(repo_id="local/xsquare_desktop",root=self.output,video_backend="pyav")
        self.assertEqual((len(ds), ds.num_episodes), (12,2))
        for i, (_, folder, _) in enumerate(items):
            for view in cameras("desktop"):
                key = "observation.images." + view
                dest = self.output / ds.meta.get_video_file_path(i, key)
                self.assertEqual(dest.read_bytes(), (folder/"clip.mp4").read_bytes())
                self.assertFalse(dest.samefile(folder/"clip.mp4"))
                self.assertEqual(ds[i*6][key].mean(dim=(1,2)).argmax().item(), 2*i)
        self.assertEqual(ds[6]["episode_index"].item(),1)
        self.assertEqual(ds[6]["frame_index"].item(),0)
        self.assertEqual(ds[6]["action"][0].item(),10)
        self.assertEqual(ds[6]["observation.state"][0].item(),0)
        self.assertEqual(tuple(ds[11]["observation.images.front_camera"].shape),(3,48,64))
        with self.assertRaises(FileExistsError):
            export(items,self.output,"desktop")

        multi = select(self.root, "desktop", ["sample switch", "pick cube"])
        for mode, selected in [("multi",multi), ("selected",select(
                self.root,"desktop",episodes=[multi[2][0],multi[0][0]]))]:
            out = self.root/mode
            if mode == "multi":
                with patch("xsquare_data.tools.lerobot_export.prepare_episode", fail_once_after_snapshot):
                    export(selected,out,"desktop")
            else:
                export(selected,out,"desktop")
            ds = LeRobotDataset(repo_id="local/xsquare_desktop",root=out,video_backend="pyav")
            sources = json.loads((out/"meta/xsquare_sources.json").read_text())
            for view in cameras("desktop"):
                key = "observation.images." + view
                mean = ds.meta.stats[key]["mean"].reshape(-1)
                red = sum(name.startswith("2027-01-01") for name, _, _ in selected) / len(selected)
                self.assertAlmostEqual(float(mean[0]), red, delta=0.02)
                self.assertAlmostEqual(float(mean[2]), 1-red, delta=0.02)
                for i, (_, folder, _) in enumerate(selected):
                    video = out / ds.meta.get_video_file_path(i, key)
                    self.assertEqual(video.read_bytes(), (folder / "clip.mp4").read_bytes())
            self.assertEqual(ds.num_episodes, len(selected))
            self.assertEqual(len(ds), 6*len(selected))
            self.assertEqual(set(sources["tasks"]), {"pick cube","sample switch"})
            for i, (name, _, m) in enumerate(selected):
                row = ds[6*i]
                self.assertEqual(row["episode_index"].item(),i)
                self.assertEqual(row["frame_index"].item(),0)
                self.assertEqual(row["task"],m["task"])
                self.assertEqual(sources["episodes"][i]["source"],name)
                self.assertEqual(sources["episodes"][i]["task"],m["task"])
