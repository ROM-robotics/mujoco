import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import mujoco
from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
MODEL_PATH = SCRIPTS_DIR.parents[1] / "box_frame_catchy_drone.xml"
sys.path.insert(0, str(SCRIPTS_DIR))

from sitl_transport import SITLTransport
from adapter_config import DroneAdapterConfig
from dataclasses import replace


class FakeMAV:
    def __init__(self) -> None:
        self.hil_sensor = []
        self.hil_gps = []
        self.hil_state = []
        self.distance = []
        self.odometry = []

    def hil_sensor_send(self, **kwargs) -> None:
        self.hil_sensor.append(kwargs)

    def hil_gps_send(self, **kwargs) -> None:
        self.hil_gps.append(kwargs)

    def hil_state_quaternion_send(self, **kwargs) -> None:
        self.hil_state.append(kwargs)

    def distance_sensor_send(self, **kwargs):
        self.distance.append(kwargs)

    def odometry_send(self, **kwargs):
        self.odometry.append(kwargs)


class FakeConnection:
    def __init__(self) -> None:
        self.mav = FakeMAV()
        self.incoming = []

    def recv_match(self, **kwargs):
        del kwargs
        if self.incoming:
            return self.incoming.pop(0)
        return None

    def close(self) -> None:
        pass


class SITLTransportTests(unittest.TestCase):
    def make_transport(self, model=None, **kwargs):
        model = model or mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        data = mujoco.MjData(model)
        connection = FakeConnection()
        with patch("sitl_transport.mavutil.mavlink_connection", return_value=connection), patch("sitl_transport.mavlink2.MAVLink", return_value=connection.mav):
            return SITLTransport(model, data, **kwargs)

    def message(self, time_usec=2000, output=0.5, armed=True):
        return SimpleNamespace(
            time_usec=time_usec, controls=(output,) * 16, mode=128 if armed else 0,
        )

    def test_send_hil_sensor_payload_shape_with_fake_connection(self):
        transport = self.make_transport(barometer_noise_std_pa=0.0, magnetometer_noise_std_tesla=0.0)

        class Payload:
            time_usec = 2000
            accelerometer_frd_mps2 = (1.0, 2.0, 9.81)
            gyroscope_frd_radps = (0.1, 0.2, 0.3)
            magnetometer_frd_tesla = (40.9e-6, 0.0, 17.2e-6)
            barometer_pressure_pa = 101325.0
            barometer_altitude_m = 1.2
            latitude_deg = 16.8661
            longitude_deg = 96.1951
            altitude_msl_m = 51.2
            position_ned_m = (0.0, 0.0, -1.2)
            velocity_ned_mps = (1.0, 2.0, -0.1)
            attitude_quaternion_ned_frd_wxyz = (1.0, 0.0, 0.0, 0.0)

        transport.send_hil_sensor_payload(Payload())

        self.assertEqual(len(transport.connection.mav.hil_sensor), 1)
        sensor = transport.connection.mav.hil_sensor[0]
        self.assertEqual(sensor["time_usec"], 2000)
        self.assertEqual(sensor["xacc"], 1.0)
        self.assertEqual(sensor["xgyro"], 0.1)
        self.assertAlmostEqual(sensor["xmag"], 0.409)
        self.assertAlmostEqual(sensor["zmag"], 0.172)
        self.assertAlmostEqual(sensor["abs_pressure"], 1013.25)
        self.assertEqual(len(transport.connection.mav.hil_gps), 1)
        self.assertEqual(len(transport.connection.mav.hil_state), 1)

    def test_stationary_barometer_is_not_constant_after_wire_quantization(self):
        import struct

        transport = self.make_transport()
        mujoco.mj_forward(transport.model, transport.data)
        from mujoco_px4_conversion import build_px4_hil_sensor_payload
        payload = build_px4_hil_sensor_payload(transport.model, transport.data)
        for _ in range(100):
            transport.send_hil_sensor_payload(payload)
        wire_pressures = [
            struct.unpack("f", struct.pack("f", row["abs_pressure"]))[0]
            for row in transport.connection.mav.hil_sensor
        ]
        self.assertGreater(len(set(wire_pressures)), 20)
        self.assertTrue(all(abs(value * 100 - payload.barometer_pressure_pa) < 0.5 for value in wire_pressures))

    def test_stationary_magnetometer_is_not_marked_as_stuck(self):
        transport = self.make_transport()
        payload = transport.adapter.sensor_payload()
        for _ in range(100):
            transport.send_hil_sensor_payload(payload)
        values = [row["xmag"] for row in transport.connection.mav.hil_sensor]
        self.assertGreater(len(set(values)), 90)
        expected = float(payload.magnetometer_frd_tesla[0]) * 1e4
        self.assertTrue(all(abs(value - expected) < 0.001 for value in values))

    def test_armed_actuator_message_applies_motor_thrust(self):
        transport = self.make_transport()
        transport.connection.incoming.append(
            SimpleNamespace(
                time_usec=2000,
                controls=(0.1, 0.2, 0.3, 0.4) + (0.0,) * 12,
                mode=128,
            )
        )

        applied = transport.apply_latest_actuator_payload()

        self.assertEqual(applied["thrust_fr"], 1.5)
        self.assertEqual(applied["thrust_rl"], 3.0)
        self.assertEqual(applied["thrust_fl"], 4.5)
        self.assertEqual(applied["thrust_rr"], 6.0)

    def test_disarmed_actuator_message_keeps_motors_off(self):
        transport = self.make_transport()
        transport.connection.incoming.append(
            SimpleNamespace(
                time_usec=2000,
                controls=(1.0,) * 16,
                mode=0,
            )
        )

        applied = transport.apply_latest_actuator_payload()

        self.assertTrue(all(value == 0.0 for value in applied.values()))
        self.assertTrue(all(value == 0.0 for value in transport.data.ctrl))

    def test_motor_command_is_held_between_messages(self):
        transport = self.make_transport()
        transport.connection.incoming.append(self.message())
        with patch("sitl_transport.time.monotonic", return_value=100.0):
            received = transport.apply_latest_actuator_payload()
        with patch("sitl_transport.time.monotonic", return_value=100.1):
            held = transport.apply_latest_actuator_payload()
        self.assertEqual(held, received)
        self.assertTrue(all(value == 7.5 for value in held.values()))

    def test_real_mavlink_parser_drains_buffered_actuator_packets(self):
        class MemoryConnection(mavutil.mavfile):
            def __init__(self, packets):
                self.buffer = packets
                super().__init__(None, "memory", input=False)

            def recv(self, n=None):
                result, self.buffer = self.buffer[:n], self.buffer[n:]
                return result

        encoder = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        packets = b"".join(
            mavutil.mavlink.MAVLink_hil_actuator_controls_message(
                timestamp, [output] * 16, 128, 0,
            ).pack(encoder)
            for timestamp, output in ((2000, 0.25), (4000, 0.5))
        )
        transport = self.make_transport()
        transport.connection = MemoryConnection(packets)
        applied = transport.apply_latest_actuator_payload()
        self.assertTrue(all(value == 7.5 for value in applied.values()))
        self.assertEqual(transport.last_actuator_payload.time_usec, 4000)
        self.assertEqual(transport.connection.buffer, b"")

    def test_wall_clock_timeout_stops_motors_and_fresh_command_recovers(self):
        transport = self.make_transport()
        transport.connection.incoming.append(self.message())
        with patch("sitl_transport.time.monotonic", return_value=100.0):
            transport.apply_latest_actuator_payload()
        # Simulation can be paused while the real link becomes stale.
        with patch("sitl_transport.time.monotonic", return_value=100.6):
            stopped = transport.apply_latest_actuator_payload()
        self.assertTrue(all(value == 0 for value in stopped.values()))
        transport.connection.incoming.append(self.message(time_usec=4000))
        with patch("sitl_transport.time.monotonic", return_value=100.7):
            resumed = transport.apply_latest_actuator_payload()
        self.assertTrue(all(value == 7.5 for value in resumed.values()))

    def test_newest_queued_disarm_takes_effect_immediately(self):
        transport = self.make_transport()
        transport.connection.incoming.extend([
            self.message(), self.message(time_usec=4000, armed=False),
        ])
        applied = transport.apply_latest_actuator_payload()
        self.assertTrue(all(value == 0 for value in applied.values()))
        self.assertFalse(transport.connection.incoming)

    def test_out_of_order_message_cannot_override_newer_command(self):
        transport = self.make_transport()
        transport.connection.incoming.extend([
            self.message(time_usec=4000, output=0.4), self.message(output=1.0),
        ])
        applied = transport.apply_latest_actuator_payload()
        self.assertTrue(all(value == 6.0 for value in applied.values()))

    def test_invalid_outputs_do_not_refresh_last_valid_command(self):
        transport = self.make_transport()
        transport.connection.incoming.append(self.message())
        with patch("sitl_transport.time.monotonic", return_value=100.0):
            transport.apply_latest_actuator_payload()
        transport.connection.incoming.append(self.message(4000, output=float("nan")))
        with patch("sitl_transport.time.monotonic", return_value=100.6):
            applied = transport.apply_latest_actuator_payload()
        self.assertTrue(all(value == 0 for value in applied.values()))

    def test_no_peer_fails_startup_instead_of_claiming_connected(self):
        transport = self.make_transport()
        with patch("sitl_transport.time.monotonic", return_value=transport.started_at + 16):
            with self.assertRaisesRegex(TimeoutError, "No PX4 actuator stream"):
                transport.apply_latest_actuator_payload()

    def test_independent_sensor_rates_and_physics_timing(self):
        model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        model.opt.timestep = 0.003  # 250 Hz cannot be an integer step count.
        transport = self.make_transport(model=model)
        for _ in range(1000):
            transport.step_once(real_time_sync=False)
        mav = transport.connection.mav
        self.assertEqual(len(mav.hil_sensor), 750)
        self.assertEqual(len(mav.hil_gps), 30)
        self.assertEqual(len(mav.hil_state), 150)
        self.assertEqual(mav.hil_sensor[0]["fields_updated"] & (1 << 10), 0)

    def test_foreign_vehicle_cannot_control_this_model(self):
        transport = self.make_transport()
        message = self.message()
        message.get_srcSystem = lambda: 2
        message.get_srcComponent = lambda: 1
        transport.connection.incoming.append(message)
        self.assertTrue(all(value == 0 for value in transport.apply_latest_actuator_payload().values()))

    def test_time_reset_requires_coordinated_px4_restart(self):
        transport = self.make_transport()
        transport.data.time = 3.0
        transport.step_once(real_time_sync=False)
        transport.data.ctrl[:] = 7.5
        transport.data.time = 0.0
        with self.assertRaisesRegex(RuntimeError, "restart PX4"):
            transport.step_once(real_time_sync=False)
        self.assertTrue(all(transport.data.ctrl == 0))

    def test_optional_rangefinder_and_vision_frames(self):
        config = DroneAdapterConfig.from_json(SCRIPTS_DIR / "configs/hexacopter.json")
        config = replace(config, publish_vision_odometry=True)
        model = mujoco.MjModel.from_xml_path(config.model_path)
        transport = self.make_transport(model=model, adapter_config=config)
        transport.data.qpos[2] = 2.0
        mujoco.mj_forward(model, transport.data)
        payload = transport.adapter.sensor_payload()
        payload = replace(payload, attitude_quaternion_ned_frd_wxyz=[2 ** -0.5, 0, 0, 2 ** -0.5], velocity_ned_mps=[1, 2, 3])
        # Use real MAVLink encoding/decoding, including v2-only odometry fields.
        class Wire:
            def __init__(self):
                self.buffer = bytearray()
            def write(self, data):
                self.buffer.extend(data)
        wire = Wire()
        transport.connection.mav = mavlink2.MAVLink(wire, srcSystem=42, srcComponent=100)
        # ODOMETRY accepts NumPy quaternions in production; match that here.
        import numpy as np
        payload = replace(payload, attitude_quaternion_ned_frd_wxyz=np.asarray(payload.attitude_quaternion_ned_frd_wxyz))
        transport._send_optional_sensors(payload)
        decoder = mavlink2.MAVLink(None)
        messages = decoder.parse_buffer(bytes(wire.buffer))
        range_message, vision = messages
        self.assertEqual(range_message.get_type(), "DISTANCE_SENSOR")
        self.assertAlmostEqual(range_message.current_distance / 100, 1.935, delta=0.01)
        self.assertEqual(range_message.orientation, mavlink2.MAV_SENSOR_ROTATION_PITCH_270)
        self.assertEqual(vision.get_type(), "ODOMETRY")
        self.assertEqual(vision.child_frame_id, mavlink2.MAV_FRAME_BODY_FRD)
        np.testing.assert_allclose([vision.vx, vision.vy, vision.vz], [2, -1, 3], atol=1e-6)
        self.assertEqual(vision.quality, 100)

    def test_gps_course_and_ground_speed_use_horizontal_velocity(self):
        transport = self.make_transport()
        payload = transport.adapter.sensor_payload()
        payload = replace(payload, velocity_ned_mps=[0, 1, 4])
        transport._send_gps(payload)
        gps = transport.connection.mav.hil_gps[-1]
        self.assertEqual(gps["vel"], 100)
        self.assertEqual(gps["cog"], 9000)


if __name__ == "__main__":
    unittest.main()
