import sys
import unittest
from pathlib import Path

import mujoco
import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
DRONE_DIR = SCRIPTS_DIR.parents[1]
sys.path.insert(0, str(SCRIPTS_DIR))
sys.path.insert(0, str(DRONE_DIR))

from box_frame_catchy_drone import update_rotor_visuals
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
        np.testing.assert_allclose(state.position_enu_m, (0.0, 0.0, 0.23))
        np.testing.assert_allclose(state.position_ned_m, (0.0, 0.0, -0.23))
        self.assertEqual(state.timestamp_usec, 0)

    def test_disarmed_drone_settles_on_ground(self):
        data = mujoco.MjData(self.model)
        joint_id = self.model.joint("root_free").id
        qpos_address = int(self.model.jnt_qposadr[joint_id])

        for _ in range(1000):
            mujoco.mj_step(self.model, data)

        self.assertAlmostEqual(float(data.qpos[qpos_address + 2]), 0.222, places=2)
        self.assertGreater(data.ncon, 0)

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
        self.assertAlmostEqual(payload.altitude_msl_m, 50.0 - (-0.23))

    def test_barometer_and_magnetometer_payloads(self):
        barometer = read_px4_barometer_payload(self.model, self.data)
        magnetometer = read_px4_magnetometer_payload(self.model, self.data)
        self.assertGreater(barometer.pressure_pa, 0.0)
        self.assertAlmostEqual(barometer.altitude_m, 0.23)
        np.testing.assert_allclose(
            magnetometer.magnetic_field_frd_tesla,
            (40.9e-6, 0.0, 17.2e-6),
            atol=1e-8,
        )

    def test_combined_hil_sensor_payload(self):
        payload = build_px4_hil_sensor_payload(self.model, self.data)
        self.assertEqual(payload.time_usec, 0)
        np.testing.assert_allclose(payload.position_ned_m, (0.0, 0.0, -0.23))
        self.assertEqual(payload.attitude_quaternion_ned_frd_wxyz.shape, (4,))

    def test_gps_and_barometer_share_msl_altitude(self):
        payload = build_px4_hil_sensor_payload(
            self.model, self.data, origin_altitude_m=50.0,
        )
        self.assertAlmostEqual(payload.barometer_altitude_m, 50.23)
        self.assertAlmostEqual(payload.barometer_altitude_m, payload.altitude_msl_m)
        self.assertLess(payload.barometer_pressure_pa, 101325.0)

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

    def test_px4_rotor_order_maps_to_model_positions(self):
        payload = parse_px4_hil_actuator_payload(
            time_usec=2000,
            controls=(0.1, 0.2, 0.3, 0.4),
        )
        applied = apply_px4_normalized_actuator_outputs(
            self.model,
            self.data,
            payload.normalized_outputs,
            armed=True,
        )
        self.assertEqual(applied["thrust_fr"], 1.5)
        self.assertEqual(applied["thrust_rl"], 3.0)
        self.assertEqual(applied["thrust_fl"], 4.5)
        self.assertEqual(applied["thrust_rr"], 6.0)

    def test_propeller_visuals_rotate_only_with_motor_output(self):
        model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        phase = {
            "thrust_fl": 0.0,
            "thrust_fr": 0.0,
            "thrust_rl": 0.0,
            "thrust_rr": 0.0,
        }
        geom_ids = {
            name: model.geom(name.replace("thrust_", "disc_")).id
            for name in phase
        }
        initial_quaternions = {
            name: model.geom_quat[geom_id].copy()
            for name, geom_id in geom_ids.items()
        }
        initial_world_rotations = {
            name: data.geom_xmat[geom_id].copy()
            for name, geom_id in geom_ids.items()
        }

        update_rotor_visuals(model, {name: 0.0 for name in phase}, phase)
        np.testing.assert_allclose(
            [phase[name] for name in phase],
            (0.0, 0.0, 0.0, 0.0),
        )

        update_rotor_visuals(model, {name: 7.5 for name in phase}, phase)
        mujoco.mj_forward(model, data)
        self.assertTrue(all(value != 0.0 for value in phase.values()))
        for name, geom_id in geom_ids.items():
            self.assertFalse(
                np.allclose(model.geom_quat[geom_id], initial_quaternions[name])
            )
            # Changing model.geom_quat alone is insufficient when MuJoCo's
            # compiled same-frame optimization still bypasses that quaternion.
            self.assertFalse(
                np.allclose(data.geom_xmat[geom_id], initial_world_rotations[name])
            )

    def test_armed_idle_rotates_and_disarm_freezes_without_changing_thrust(self):
        model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        data = mujoco.MjData(model)
        names = ("thrust_fl", "thrust_fr", "thrust_rl", "thrust_rr")
        phase = dict.fromkeys(names, 0.0)
        output = dict.fromkeys(names, 0.0)
        update_rotor_visuals(model, output, phase, armed=True)
        self.assertTrue(all(value != 0.0 for value in phase.values()))
        idle_phase = phase.copy()
        # A disarm overrides even nonzero/stale visual inputs.
        update_rotor_visuals(model, dict.fromkeys(names, 15.0), phase, armed=False)
        self.assertEqual(phase, idle_phase)
        np.testing.assert_array_equal(data.ctrl, np.zeros(4))
        self.assertEqual(output, dict.fromkeys(names, 0.0))

    def test_flight_spins_faster_than_idle_with_opposite_rotor_directions(self):
        model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        names = ("thrust_fl", "thrust_fr", "thrust_rl", "thrust_rr")
        idle_phase = dict.fromkeys(names, 0.0)
        flight_phase = idle_phase.copy()
        update_rotor_visuals(model, dict.fromkeys(names, 0.0), idle_phase, armed=True)
        update_rotor_visuals(model, dict.fromkeys(names, 7.5), flight_phase, armed=True)
        self.assertGreater(flight_phase["thrust_fl"], idle_phase["thrust_fl"])
        self.assertAlmostEqual(flight_phase["thrust_fl"], flight_phase["thrust_rr"])
        self.assertAlmostEqual(flight_phase["thrust_fr"], flight_phase["thrust_rl"])
        self.assertAlmostEqual(flight_phase["thrust_fl"] + flight_phase["thrust_fr"], 2 * np.pi)


if __name__ == "__main__":
    unittest.main()
