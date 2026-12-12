import sys
import unittest
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parents[1]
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
            magnetometer_frd_tesla = (22e-6, 0.0, -43e-6)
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
        self.assertEqual(len(transport.connection.mav.hil_gps), 1)
        self.assertEqual(len(transport.connection.mav.hil_state), 1)


if __name__ == "__main__":
    unittest.main()
