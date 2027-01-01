import csv
import importlib.util
import json
import subprocess
import unittest

from tests import test_dataset as fixtures
from xsquare_data.tools.dataset import select
from xsquare_data.tools.lerobot_export import export


@unittest.skipUnless(importlib.util.find_spec("lerobot"), "optional LeRobot dependency")
class FullExport(unittest.TestCase):
    def test_extended_fields(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        import pyarrow.parquet as pq

        case = fixtures.DatasetTests()
        case.setUp()
        self.addCleanup(case.doCleanups)
        stamp = 1798828556957193302
        for day in ("2027-01-01", "2027-01-02"):
            folder = case.record(day)
            if day == "2027-01-01":
                for side in ("left", "right"):
                    old = folder/f"master_{side}_gripper.csv"
                    with old.open() as f:
                        lines = list(csv.reader(f))
                    with old.open("w") as f:
                        writer = csv.writer(f)
                        writer.writerow(lines[0]+["jaw_velocity","jaw_effort"])
                        writer.writerows(row+[0,0] for row in lines[1:])
            subprocess.run([str(fixtures.FFMPEG), "-loglevel", "error", "-f", "lavfi", "-i",
                            "testsrc2=size=64x48:rate=30", "-frames:v", "6", "-c:v", "libx264",
                            str(folder/"clip.mp4")], check=True)
        meta = json.loads((folder/"episode.json").read_text())
        (folder/"raw").mkdir()
        (folder/"raw/data.mjpg").write_bytes(b"original")
        meta["files"]["left_arm_pose"] = {"csv": "pose.csv"}
        with (folder/"pose.csv").open("w") as f:
            writer = csv.writer(f)
            writer.writerow("frame source_ns quality frame_id x_m y_m z_m qx qy qz qw".split())
            for i in range(6):
                writer.writerow([i,1+(i*10**9+15)//30,"exact","neutral",.123456789123,0,0,0,0,0,1])
        (folder/"episode.json").write_text(json.dumps(meta))
        path = folder/"left_arm.csv"
        with path.open() as f:
            rows = list(csv.reader(f))
        with path.open("w") as f:
            writer = csv.writer(f)
            writer.writerow(rows[0] + "j_velocity j_effort raw_source_ns raw_source_end_ns received_ns received_end_ns".split())
            for i, row in enumerate(rows[1:]):
                writer.writerow(row + [1.25, -2.5 if i else "", stamp+i, stamp+i+2, stamp+i+3, stamp+i+4])
        export(select(case.root,"desktop","sample switch"),case.output,"desktop")
        dataset = LeRobotDataset(repo_id="local/xsquare_desktop",root=case.output,video_backend="pyav")
        frame = dataset[6]
        self.assertEqual(frame["observation.raw_source_ns"].item(),stamp)
        self.assertEqual(frame["observation.received_end_ns"].item(),stamp+4)
        self.assertEqual(len(frame["observation.position"]),28)
        self.assertEqual(frame["observation.velocity"].item(),1.25)
        self.assertEqual(frame["observation.valid_effort"].item(),0)
        self.assertEqual(dataset[7]["observation.effort"].item(),-2.5)
        self.assertEqual(dataset[0]["observation.valid_end_pose"].sum().item(),0)
        self.assertAlmostEqual(frame["observation.end_pose"][0].item(),.123456789123)
        table = pq.read_table(next((case.output/"data").rglob("*.parquet")))
        self.assertEqual(table["observation.end_pose"][6].as_py()[0],.123456789123)
        for src in folder.rglob("*"):
            if src.is_file():
                dst = case.output/"xsquare_originals/episode_000001"/src.relative_to(folder)
                self.assertEqual(dst.read_bytes(),src.read_bytes())
