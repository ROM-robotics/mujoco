import json
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
from adapter_config import DroneAdapterConfig, RotorConfig
from drone_adapter import MuJoCoPX4Adapter
from mujoco_px4_conversion import build_px4_hil_sensor_payload
from frame_conversion import quaternion_to_rotation_matrix


class DroneAdapterTests(unittest.TestCase):
    def load(self, filename="catchy.json", **changes):
        config = replace(DroneAdapterConfig.from_json(SCRIPTS / "configs" / filename), **changes)
        model = mujoco.MjModel.from_xml_path(config.model_path)
        return MuJoCoPX4Adapter(model, mujoco.MjData(model), config)

    def test_default_payload_matches_existing_catchy_adapter(self):
        adapter = self.load()
        old = build_px4_hil_sensor_payload(adapter.model, adapter.data, 16.8661, 96.1951, 50.0)
        new = adapter.sensor_payload()
        for name in ("position_ned_m", "velocity_ned_mps", "accelerometer_frd_mps2", "gyroscope_frd_radps", "magnetometer_frd_tesla"):
            np.testing.assert_allclose(getattr(old, name), getattr(new, name), atol=1e-9)
        np.testing.assert_allclose(quaternion_to_rotation_matrix(old.attitude_quaternion_ned_frd_wxyz), quaternion_to_rotation_matrix(new.attitude_quaternion_ned_frd_wxyz), atol=1e-9)

    def test_renamed_six_rotor_model_maps_sparse_channels(self):
        adapter = self.load("hexacopter.json")
        controls = [float("nan")] * 16
        for i, rotor in enumerate(adapter.config.rotors):
            controls[rotor.channel] = (i + 1) / 10
        payload = adapter.parse_controls(2000, controls)
        applied = adapter.apply_controls(payload, True)
        self.assertEqual(len(applied), 6)
        np.testing.assert_allclose(list(applied.values()), np.arange(1, 7) * 1.2)
        np.testing.assert_allclose(adapter.data.ctrl, np.arange(1, 7) * 1.2)
        adapter.stop()
        np.testing.assert_array_equal(adapter.data.ctrl, np.zeros(6))

    def test_disarm_stops_even_if_packet_outputs_are_nan(self):
        adapter = self.load("hexacopter.json")
        payload = adapter.parse_controls(0, [float("nan")] * 16, armed=False)
        self.assertTrue(all(value == 0 for value in adapter.apply_controls(payload, False).values()))

    def test_short_or_invalid_motor_packets_fail(self):
        adapter = self.load("hexacopter.json")
        for controls in ([1] * 4, [float("nan")] * 16):
            with self.assertRaises(ValueError):
                adapter.parse_controls(0, controls)

    def test_px4_export_matches_model_axes_and_channel_mapping(self):
        adapter = self.load()
        parameters = adapter.px4_parameters()
        self.assertAlmostEqual(parameters["CA_ROTOR0_PX"], 0.54)
        self.assertAlmostEqual(parameters["CA_ROTOR0_PY"], 0.54)
        self.assertAlmostEqual(parameters["CA_ROTOR0_KM"], 0.05)
        self.assertAlmostEqual(parameters["CA_ROTOR2_KM"], -0.05)
        self.assertAlmostEqual(parameters["MPC_THR_HOVER"], 3.44432 * 9.81 / 60)
        hex_parameters = self.load("hexacopter.json").px4_parameters()
        self.assertEqual(hex_parameters["CA_ROTOR_COUNT"], 6)
        self.assertEqual(hex_parameters["MAV_TYPE"], 13)
        self.assertEqual(hex_parameters["PWM_MAIN_FUNC3"], 102)
        self.assertEqual(hex_parameters["PWM_MAIN_FUNC2"], 0)
        self.assertEqual(hex_parameters["PWM_MAIN_FUNC11"], 106)

    def test_native_rotated_offset_imu_matches_rigid_point_kinematics(self):
        config = DroneAdapterConfig.from_json(SCRIPTS / "configs/hexacopter.json")
        xml = Path(config.model_path).read_text().replace('<site name="imu_center" pos="0 0 0"/>', '<site name="imu_center" pos="0.1 0 0" quat="0.7071067812 0 0 0.7071067812"/>')
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        native = MuJoCoPX4Adapter(model, data, config)
        calculated = MuJoCoPX4Adapter(model, data, replace(config, accelerometer_sensor=None, gyroscope_sensor=None))
        data.qvel[native.dof_address + 5] = 2.0
        mujoco.mj_forward(model, data)
        a, b = native.sensor_payload(), calculated.sensor_payload()
        np.testing.assert_allclose(a.accelerometer_frd_mps2, b.accelerometer_frd_mps2, atol=1e-6)
        np.testing.assert_allclose(a.gyroscope_frd_radps, [0, 0, -2], atol=1e-6)
        self.assertAlmostEqual(float(a.accelerometer_frd_mps2[0]), -0.4, places=5)

    def test_world_frame_conventions_produce_same_ned_position(self):
        base = self.load()
        xml = Path(base.config.model_path).read_text()
        for world, gravity, position in (("ENU", "0 0 -9.81", [2, 1, 3]), ("NWU", "0 0 -9.81", [1, -2, 3]), ("NED", "0 0 9.81", [1, 2, -3])):
            model = mujoco.MjModel.from_xml_string(xml.replace('gravity="0 0 -9.81"', f'gravity="{gravity}"'))
            data = mujoco.MjData(model)
            adapter = MuJoCoPX4Adapter(model, data, replace(base.config, world_frame=world))
            data.qpos[adapter.qpos_address:adapter.qpos_address + 3] = position
            mujoco.mj_forward(model, data)
            np.testing.assert_allclose(adapter.sensor_payload().position_ned_m, [1, 2, -3])

    def test_frd_model_uses_its_own_body_axes(self):
        base = self.load()
        xml = Path(base.config.model_path).read_text().replace("gear=\"0 0 1", "gear=\"0 0 -1")
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        adapter = MuJoCoPX4Adapter(model, data, replace(base.config, body_frame="FRD"))
        data.qvel[adapter.dof_address + 3:adapter.dof_address + 6] = [0.1, 0.2, 0.3]
        mujoco.mj_forward(model, data)
        np.testing.assert_allclose(adapter.sensor_payload().gyroscope_frd_radps, [0.1, 0.2, 0.3])

    def test_addresses_are_not_assumed_to_start_at_zero(self):
        base = self.load()
        xml = Path(base.config.model_path).read_text().replace('<worldbody>', '<worldbody><body name="other" pos="10 0 1"><freejoint/><geom type="sphere" size="0.1"/></body>')
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        adapter = MuJoCoPX4Adapter(model, data, base.config)
        self.assertEqual(adapter.qpos_address, 7)
        np.testing.assert_allclose(adapter.sensor_payload().position_ned_m, [0, 0, -0.23])

    def test_missing_yaw_authority_is_rejected(self):
        adapter = self.load()
        adapter.model.actuator_gear[:, 3:] = 0
        with self.assertRaisesRegex(ValueError, "yaw"):
            MuJoCoPX4Adapter(adapter.model, adapter.data, adapter.config)

    def test_insufficient_thrust_is_rejected(self):
        adapter = self.load()
        adapter.model.actuator_ctrlrange[:, 1] = 0.1
        with self.assertRaisesRegex(ValueError, "weight"):
            MuJoCoPX4Adapter(adapter.model, adapter.data, adapter.config)

    def test_invalid_or_duplicate_configuration_is_rejected(self):
        for changes in (dict(world_frame="XYZ"), dict(body_name=1), dict(rotors=(RotorConfig("a", 0),) * 4), dict(range_max_m=-1), dict(accelerometer_sensor="acc")):
            with self.assertRaises(ValueError):
                DroneAdapterConfig(**changes)
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "bad.json"
            path.write_text(json.dumps({"rotors": [{"actuator": "a", "channel": 0, "typo": 2}]}))
            with self.assertRaises(ValueError):
                DroneAdapterConfig.from_json(path)


if __name__ == "__main__":
    unittest.main()
