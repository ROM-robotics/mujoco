import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import mujoco

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
MODEL_PATH = SCRIPTS_DIR.parents[1] / "box_frame_catchy_drone.xml"
sys.path.insert(0, str(SCRIPTS_DIR))

from sitl_transport import SITLTransport


class FakeMAV:
    def __init__(self) -> None:
        self.hil_sensor = []
        self.hil_gps = []
        self.hil_state = []

    def hil_sensor_send(self, **kwargs) -> None:
        self.hil_sensor.append(kwargs)

    def hil_gps_send(self, **kwargs) -> None:
        self.hil_gps.append(kwargs)

    def hil_state_quaternion_send(self, **kwargs) -> None:
        self.hil_state.append(kwargs)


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
    def test_send_hil_sensor_payload_shape_with_fake_connection(self):
        model = None
        transport = object.__new__(SITLTransport)
        transport.connection = FakeConnection()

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

    def test_armed_actuator_message_applies_motor_thrust(self):
        model = mujoco.MjModel.from_xml_path(
            str(MODEL_PATH)
        )
        data = mujoco.MjData(model)
        transport = object.__new__(SITLTransport)
        transport.model = model
        transport.data = data
        transport.connection = FakeConnection()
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
        model = mujoco.MjModel.from_xml_path(
            str(MODEL_PATH)
        )
        data = mujoco.MjData(model)
        transport = object.__new__(SITLTransport)
        transport.model = model
        transport.data = data
        transport.connection = FakeConnection()
        transport.connection.incoming.append(
            SimpleNamespace(
                time_usec=2000,
                controls=(1.0,) * 16,
                mode=0,
            )
        )

        applied = transport.apply_latest_actuator_payload()

        self.assertTrue(all(value == 0.0 for value in applied.values()))
        self.assertTrue(all(value == 0.0 for value in data.ctrl))


if __name__ == "__main__":
    unittest.main()
