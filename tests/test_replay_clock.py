import unittest
from unittest.mock import patch
import numpy as np
from xsquare_data.playback.motion_replay import DT, VEL, ACC
from xsquare_data.playback.timing import fit, interpolate


class ReplayClock(unittest.TestCase):
    def test_direct_uses_original_clock_and_samples(self):
        t = np.arange(101)*.005
        data = np.tile(.001*np.sin(t*12), (14,1)).T
        with patch("xsquare_data.playback.timing._indices", side_effect=AssertionError):
            path, _, passes, chosen = fit(t, data, DT, VEL, ACC)
        self.assertEqual(passes, 0)
        np.testing.assert_allclose(chosen, t[::10], atol=1e-12)
        np.testing.assert_allclose(path, data[::10], atol=1e-12)

    def test_both_arms_and_grippers_share_one_unfiltered_clock(self):
        t = np.arange(201)*.005
        q = np.zeros((201, 14))
        q[:,0] = t*.7
        q[:,7] = -t**2*.3
        q[:,13] = np.clip((t-.3)*1.7, 0, .35)
        path, _, passes, chosen = fit(t, q, DT, VEL, ACC)
        self.assertEqual(passes, 1)
        np.testing.assert_array_equal(path, interpolate(chosen, t, q))
        self.assertEqual(chosen[0], 0)
        self.assertEqual(chosen[-1], t[-1])
        self.assertTrue(np.all((np.diff(chosen)>0) & (np.diff(chosen)<=DT+1e-10)))

    def test_desktop_grip_uses_feedback_budget_without_old_rate_cap(self):
        from tests.test_desktop_motion import config
        from xsquare_data.desktop.motion import hardware
        from xsquare_data.playback.motion_replay import (
            validate, dynamics, TRACKING_RAD, FINAL_TRACKING_RAD,
        )
        hw = hardware(config())
        velocity, acceleration = dynamics(hw)
        self.assertAlmostEqual(velocity[6]*DT + FINAL_TRACKING_RAD, TRACKING_RAD)
        self.assertEqual(velocity[:6], (1.12,)*6)
        self.assertEqual(acceleration[:6], (3.91,)*6)
        # A sampled opening ramp that reaches 0.50 rad/s without a jump.
        rates = np.r_[np.arange(1,11),np.arange(9,-1,-1)]*.05
        data = np.zeros((len(rates)+1,14))
        data[1:,6] = data[1:,13] = rates.cumsum()*DT
        path, _, passes, _ = fit(np.arange(len(data))*DT, data, DT, velocity, acceleration)
        self.assertEqual(passes, 0)
        self.assertGreater(validate(path, hw)[0], .45)
        with self.assertRaises(ValueError):
            validate(path, {"arms":hw["arms"]})

    def test_invalid_clock_rejected(self):
        for bad in ([0, 0], [0, -.1], [0, np.nan]):
            with self.assertRaises(ValueError):
                fit(bad, np.zeros((2,14)), DT, VEL, ACC)
