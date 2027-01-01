"""Regression tests for the handoff between file order and simulated controllers."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from tests.clock_lab.channels import MOCK_NAMES, controller_columns
from tests.clock_lab.verify import verify
from tests.test_desktop_motion import fixture
from xsquare_data.playback.source_clock import FRAME, frames


class ClockMapping(unittest.TestCase):
    def test_separate_arms_from_jaws(self):
        self.assertEqual(
            controller_columns(range(14)),
            (0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12, 6, 13),
        )
        self.assertEqual(MOCK_NAMES[6], "mock_right_arm_joint1")
        self.assertEqual(MOCK_NAMES[11], "mock_right_arm_joint6")
        self.assertEqual(
            MOCK_NAMES[12:], ["mock_left_arm_gripper", "mock_right_arm_gripper"]
        )
        with self.assertRaises(ValueError):
            controller_columns(range(13))

    def test_csv_comparison_detects_old_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            fixture(root)
            data = frames(root)
            ts = [dt for dt, _ in data]
            rows = [FRAME.unpack(packet)[2:] for _, packet in data]
            path = root / "lab.npz"
            np.savez(path, names=MOCK_NAMES, ts=ts, q=rows)
            with self.assertRaises(AssertionError):
                verify(path, root)
            np.savez(
                path, names=MOCK_NAMES, ts=ts, q=list(map(controller_columns, rows))
            )
            verify(path, root)


class MockImpedance(unittest.TestCase):
    def test_topic_channels_and_units(self):
        from tests.clock_lab.impedance import ARM_PLUGIN, GRIPPER_PLUGIN, mock_params

        types, params = mock_params(MOCK_NAMES, "topics")
        for side, offset in (("left", 0), ("right", 6)):
            grip = "sim_" + side
            arm = grip + "_arm"
            self.assertEqual(types[grip], GRIPPER_PLUGIN)
            self.assertEqual(types[arm], ARM_PLUGIN)
            self.assertFalse(params[grip]["normalize_command"])
            self.assertEqual(
                params[grip]["gripper_joint_name"], "mock_" + side + "_arm_gripper"
            )
            self.assertEqual(
                params[arm]["robot_joint_names"], MOCK_NAMES[offset : offset + 6]
            )
            self.assertEqual(params[grip]["joint_position_limit_upper"], 1.53)

    def test_repeated_sample_and_jaw_zero(self):
        from tests.clock_lab.impedance import mock_targets

        t = np.array([0, 5281726, 10329429, 14895427, 20081764])
        q = np.zeros((len(t), 14))
        q[:, 8] = [-1.6499643, -1.6392269, -1.6392269, -1.6173677, -1.6081648]
        q[:, 12] = -0.00134
        q[:, 13] = [-0.02995, 0.01, 0.15, 0.45, 0.76]
        original = q.copy()
        result = mock_targets(t, q)
        np.testing.assert_array_equal(q, original)
        self.assertEqual(np.argwhere(result[:, :12] != q[:, :12]).tolist(), [[2, 8]])
        self.assertAlmostEqual(result[2, 8], np.interp(t[2], t[[1, 3]], q[[1, 3], 8]))
        np.testing.assert_array_equal(result[:, 12:], np.maximum(q[:, 12:], 0))
        self.assertLess(
            np.max(np.abs(np.diff(result[:, 8])) / (np.diff(t) / 1e9)), 4.188
        )

    def test_unexplained_steps_are_not_filled(self):
        from tests.clock_lab.impedance import mock_targets

        t = np.arange(5) * 5_000_000
        for j3 in (
            [0, 0.01, 0.011, 0.04, 0.05],
            [0, 0.01, 0.01, 0.07, 0.08],
            [0, 0.01, 0.01, 0.04, 0.03],
        ):
            q = np.zeros((len(t), 14))
            q[:, 8] = j3
            with self.assertRaises(ValueError):
                mock_targets(t, q)
        q = np.zeros((len(t), 14))
        for bad in [-0.031, 1.54, np.nan]:
            q[0, 13] = bad
            with self.assertRaises(ValueError):
                mock_targets(t, q)
