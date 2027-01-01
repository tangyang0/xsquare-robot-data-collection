import unittest
from xsquare_data.wheeled.stationary import stationary


class Stability(unittest.TestCase):
    def test_stationary(self):
        history = {
            k: [(1, (0.0,) * n), (1.3, (0.0,) * n)]
            for k, n in ((3, 2), (4, 1), (5, 3), (6, 6), (7, 1), (14, 6), (15, 1))
        }
        self.assertTrue(stationary(history, 1.31))
        self.assertFalse(stationary(history, 1.7))
        history[6][-1] = (1.3, (0.02,) * 6)
        self.assertFalse(stationary(history, 1.31))
