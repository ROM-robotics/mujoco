import math
import sys
import unittest
from pathlib import Path

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS_DIR))

from frame_conversion import (
    ENU_TO_NED,
    degrees_to_radians,
    enu_to_ned,
    geodetic_to_local_ned,
    local_ned_to_geodetic,
    ned_to_enu,
    normalize_quaternion,
    pressure_to_altitude,
    quaternion_mujoco_flu_to_px4_frd,
    normalized_to_range,
    radians_to_degrees,
    rpm_to_rad_per_sec,
    seconds_to_usec,
    usec_to_seconds,
)


class FrameConversionTests(unittest.TestCase):
    def test_enu_ned_origin(self):
        np.testing.assert_array_equal(
            enu_to_ned((0.0, 0.0, 0.0)),
            (0.0, 0.0, 0.0),
        )

    def test_enu_ned_basis(self):
        np.testing.assert_allclose(enu_to_ned((1.0, 0.0, 0.0)), (0.0, 1.0, 0.0))
        np.testing.assert_allclose(enu_to_ned((0.0, 1.0, 0.0)), (1.0, 0.0, 0.0))
        np.testing.assert_allclose(enu_to_ned((0.0, 0.0, 1.0)), (0.0, 0.0, -1.0))

    def test_enu_ned_round_trip(self):
        enu = (1.0, -2.0, 3.5)
        np.testing.assert_allclose(ned_to_enu(enu_to_ned(enu)), enu)
        np.testing.assert_allclose(ENU_TO_NED @ ENU_TO_NED, np.eye(3))

    def test_timestamp_conversion(self):
        self.assertEqual(seconds_to_usec(1.5), 1_500_000)
        self.assertEqual(usec_to_seconds(1_500_000), 1.5)
        self.assertEqual(seconds_to_usec(0.002), 2_000)

    def test_unit_conversions(self):
        self.assertAlmostEqual(degrees_to_radians(90.0), math.pi / 2.0)
        self.assertAlmostEqual(radians_to_degrees(math.pi), 180.0)
        self.assertAlmostEqual(rpm_to_rad_per_sec(60.0), 2.0 * math.pi)
        self.assertEqual(normalized_to_range(0.0, 0.0, 15.0), 0.0)
        self.assertEqual(normalized_to_range(1.0, 0.0, 15.0), 15.0)

    def test_barometric_round_trip(self):
        altitude_m = 1200.0
        pressure_pa = 101325.0 * (1.0 - altitude_m / 44330.0) ** 5.255
        self.assertAlmostEqual(
            pressure_to_altitude(pressure_pa),
            altitude_m,
            places=1,
        )

    def test_identity_quaternion_flu_to_frd_is_normalized(self):
        px4_quaternion = quaternion_mujoco_flu_to_px4_frd((1.0, 0.0, 0.0, 0.0))
        np.testing.assert_allclose(np.linalg.norm(px4_quaternion), 1.0)

    def test_geodetic_local_round_trip(self):
        lat, lon, alt = local_ned_to_geodetic(
            100.0,
            200.0,
            -350.0,
            16.8661,
            96.1951,
            50.0,
        )
        ned = geodetic_to_local_ned(
            lat,
            lon,
            alt,
            16.8661,
            96.1951,
            50.0,
        )
        np.testing.assert_allclose(ned, (100.0, 200.0, -350.0), atol=0.02)


if __name__ == "__main__":
    unittest.main()
