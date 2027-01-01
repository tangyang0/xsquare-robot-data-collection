"""No network or control interfaces; synthetic CSV and offline trajectory checks."""

import csv, unittest, tempfile, math
from pathlib import Path
from xsquare_data.playback.motion_replay import retime, metrics, identical_head_duplicates


class Trajectory(unittest.TestCase):
    def test_turn(self):
        path = [(0.005 * min(i, 120 - i),) * 14 for i in range(121)]
        p, errors, passes, _ = retime(path, 0.008)
        self.assertGreater(passes, 0)
        self.assertLess(max(errors), 0.02)
        self.assertAlmostEqual(p[0][0], 0)
        self.assertAlmostEqual(p[-1][0], 0)
        self.assertLessEqual(max(metrics(p)[2:]), 1.000001)

    def test_repeated_header(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d).resolve()
            (root / "robot").mkdir()
            m = {
                "reference": {"3": [0, 0]},
                "stats": {"head_joint_states": dict(count=3, duplicates=1)},
            }

            def check(t, x):
                with (root / "robot/head.csv").open("w") as f:
                    w = csv.writer(f)
                    w.writerow(
                        [
                            "source_ns",
                            "received_ns",
                            "head_pitch_joint_position",
                            "head_yaw_joint_position",
                        ]
                    )
                    w.writerows(
                        [(1, 2, 0, 0), (t, 3, x, 0), (20000001, 20000002, 0, 0)]
                    )
                return identical_head_duplicates(root, m)

            self.assertTrue(check(1, 0))
            self.assertFalse(check(1, 0.001))
            self.assertFalse(check(0, 0))
            self.assertFalse(check(1, math.nan))
