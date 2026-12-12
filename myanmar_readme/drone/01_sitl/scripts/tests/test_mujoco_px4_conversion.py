import sys
import unittest
from pathlib import Path

import mujoco
import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS_DIR))

from mujoco_px4_conversion import (
    apply_px4_normalized_actuator_outputs,
    build_px4_hil_sensor_payload,
    parse_px4_hil_actuator_payload,
    read_px4_barometer_payload,
    read_px4_gps_payload,
    read_px4_imu_payload,
    read_px4_magnetometer_payload,
    read_drone_state,
)


LOCAL_MODEL_PATH = (
    Path(__file__).resolve().parents[1].parent
    / "box_frame_catchy_drone.xml"
)
PARENT_MODEL_PATH = (
    Path(__file__).resolve().parents[3]
    / "box_frame_catchy_drone.xml"
)
MODEL_PATH = LOCAL_MODEL_PATH if LOCAL_MODEL_PATH.exists() else PARENT_MODEL_PATH


class MuJoCoPX4ConversionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        cls.data = mujoco.MjData(cls.model)

    def test_initial_state(self):
        state = read_drone_state(self.model, self.data)
        np.testing.assert_allclose(state.position_enu_m, (0.0, 0.0, 1.2))
        np.testing.assert_allclose(state.position_ned_m, (0.0, 0.0, -1.2))
        self.assertEqual(state.timestamp_usec, 0)

    def test_disarmed_output_is_zero(self):
        outputs = {
            "thrust_fl": 1.0,
            "thrust_fr": 1.0,
            "thrust_rl": 1.0,
            "thrust_rr": 1.0,
        }
        applied = apply_px4_normalized_actuator_outputs(
            self.model,
            self.data,
            outputs,
            armed=False,
        )
        self.assertEqual(set(applied), set(outputs))
        self.assertTrue(all(value == 0.0 for value in applied.values()))
        np.testing.assert_array_equal(self.data.ctrl, np.zeros(4))

    def test_armed_outputs_map_to_ctrl_range(self):
        outputs = {
            "thrust_fl": 0.0,
            "thrust_fr": 0.25,
            "thrust_rl": 0.5,
            "thrust_rr": 1.0,
        }
        applied = apply_px4_normalized_actuator_outputs(
            self.model,
            self.data,
            outputs,
            armed=True,
        )
        np.testing.assert_allclose(
            [applied["thrust_fl"], applied["thrust_fr"],
             applied["thrust_rl"], applied["thrust_rr"]],
            (0.0, 3.75, 7.5, 15.0),
        )

    def test_imu_payload_shapes_and_timestamp(self):
        mujoco.mj_forward(self.model, self.data)
        payload = read_px4_imu_payload(self.model, self.data)
        self.assertEqual(payload.accelerometer_frd_mps2.shape, (3,))
        self.assertEqual(payload.gyroscope_frd_radps.shape, (3,))
        self.assertEqual(payload.time_usec, 0)

    def test_gps_payload_at_origin(self):
        payload = read_px4_gps_payload(
            self.model,
            self.data,
            origin_latitude_deg=16.8661,
            origin_longitude_deg=96.1951,
            origin_altitude_m=50.0,
        )
        self.assertAlmostEqual(payload.latitude_deg, 16.8661)
        self.assertAlmostEqual(payload.longitude_deg, 96.1951)
        self.assertAlmostEqual(payload.altitude_msl_m, 50.0 - (-1.2))

    def test_barometer_and_magnetometer_payloads(self):
        barometer = read_px4_barometer_payload(self.model, self.data)
        magnetometer = read_px4_magnetometer_payload(self.model, self.data)
        self.assertGreater(barometer.pressure_pa, 0.0)
        self.assertAlmostEqual(barometer.altitude_m, 1.2)
        self.assertEqual(magnetometer.magnetic_field_frd_tesla.shape, (3,))

    def test_combined_hil_sensor_payload(self):
        payload = build_px4_hil_sensor_payload(self.model, self.data)
        self.assertEqual(payload.time_usec, 0)
        np.testing.assert_allclose(payload.position_ned_m, (0.0, 0.0, -1.2))
        self.assertEqual(payload.attitude_quaternion_ned_frd_wxyz.shape, (4,))

    def test_parse_and_disarm_hil_actuator_payload(self):
        payload = parse_px4_hil_actuator_payload(
            time_usec=2000,
            controls=(0.0, 0.25, 0.5, 1.0),
        )
        np.testing.assert_allclose(
            list(payload.normalized_outputs.values()),
            (0.0, 0.25, 0.5, 1.0),
        )
        applied = apply_px4_normalized_actuator_outputs(
            self.model,
            self.data,
            payload.normalized_outputs,
            armed=False,
        )
        self.assertTrue(all(value == 0.0 for value in applied.values()))


if __name__ == "__main__":
    unittest.main()
