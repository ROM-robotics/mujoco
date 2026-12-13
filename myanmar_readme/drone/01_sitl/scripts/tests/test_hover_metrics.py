import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hover_test import summarize


class HoverMetricsTests(unittest.TestCase):
    def samples(self, **offsets):
        baseline = dict(
            x_m=1.0, y_m=2.0, z_m=2.222,
            vx_mps=0.0, vy_mps=0.0, vz_mps=0.0,
            roll_deg=0.0, pitch_deg=0.0,
            fl_n=8.45, fr_n=8.45, rl_n=8.45, rr_n=8.45,
        )
        baseline.update(offsets)
        return [dict(baseline, time_s=float(t)) for t in range(31)]

    def test_stationary_hover_at_nonzero_target_passes(self):
        result = summarize(self.samples(), np.array([1.0, 2.0, 2.222]))
        self.assertTrue(result["passed"])
        self.assertEqual(result["duration_s"], 30.0)
        self.assertEqual(result["max_altitude_error_m"], 0.0)
        self.assertAlmostEqual(result["mean_motor_thrust_n"]["fl"], 8.45)

    def test_stationary_hover_away_from_target_still_fails(self):
        result = summarize(self.samples(x_m=1.3), np.array([1.0, 2.0, 2.222]))
        self.assertFalse(result["passed"])
        self.assertAlmostEqual(result["max_horizontal_error_m"], 0.3)

    def test_altitude_error_is_measured_against_requested_height(self):
        result = summarize(self.samples(z_m=2.432), np.array([1.0, 2.0, 2.222]))
        self.assertFalse(result["passed"])
        self.assertAlmostEqual(result["altitude_rmse_m"], 0.21)

    def test_excessive_pitch_fails(self):
        result = summarize(self.samples(pitch_deg=-5.1), np.array([1.0, 2.0, 2.222]))
        self.assertFalse(result["passed"])
        self.assertEqual(result["max_tilt_deg"], 5.1)

    def test_speed_uses_all_three_axes(self):
        result = summarize(self.samples(vx_mps=0.2, vy_mps=0.2, vz_mps=0.2), np.array([1.0, 2.0, 2.222]))
        self.assertFalse(result["passed"])
        self.assertAlmostEqual(result["max_speed_mps"], np.sqrt(0.12))

    def test_missing_hover_window_cannot_pass(self):
        self.assertFalse(summarize([], np.zeros(3))["passed"])


if __name__ == "__main__":
    unittest.main()
