import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from check_sitl_connection import TelemetryHealth, gcs_heartbeat_valid


class ConnectionHealthTests(unittest.TestCase):
    def message(self, kind, system=1, **fields):
        return SimpleNamespace(
            get_type=lambda: kind,
            get_srcSystem=lambda: system,
            get_srcComponent=lambda: 1,
            **fields,
        )

    def test_heartbeat_alone_does_not_pass_telemetry_and_parameter_checks(self):
        health = TelemetryHealth()
        health.observe(self.message("HEARTBEAT", autopilot=12), 10.0)
        self.assertNotIn("PX4 heartbeat", health.missing(10.1))
        self.assertIn("PX4 attitude telemetry", health.missing(10.1))
        self.assertIn("MAV_SYS_ID parameter response", health.missing(10.1))

    def test_complete_connection_becomes_unhealthy_when_traffic_stops(self):
        health = TelemetryHealth()
        health.observe(self.message("HEARTBEAT", autopilot=12), 10.0)
        health.observe(self.message("ATTITUDE"), 10.0)
        health.observe(self.message("PARAM_VALUE", param_id=b"MAV_SYS_ID\x00", param_value=1.0), 10.0)
        self.assertEqual(health.missing(10.1), [])
        self.assertEqual(health.missing(15.1), ["PX4 heartbeat", "PX4 attitude telemetry"])

    def test_other_system_cannot_satisfy_heartbeat_check(self):
        health = TelemetryHealth()
        health.observe(self.message("HEARTBEAT", system=255, autopilot=12), 10.0)
        self.assertIn("PX4 heartbeat", health.missing(10.1))

    def test_gcs_requires_received_heartbeat_on_gcs_port(self):
        block = """
instance #0:
    GCS heartbeat valid
    Received Messages:
      sysid:255, compid:190, Total: 100
        msgid:    0, Rate: 1.0 Hz, last 0.50s ago
    transport protocol: UDP (18570, remote port: 14550)
"""
        self.assertTrue(gcs_heartbeat_valid(block))
        self.assertFalse(gcs_heartbeat_valid(block.replace("18570", "14580")))
        self.assertFalse(gcs_heartbeat_valid(block.replace("GCS heartbeat valid", "")))
        self.assertFalse(gcs_heartbeat_valid(block.replace("0.50s", "5.50s")))
        self.assertFalse(gcs_heartbeat_valid(block.replace("msgid:    0", "msgid:   20")))

    def test_offboard_gcs_cannot_mask_missing_qgc(self):
        status = """
instance #0:
    transport protocol: UDP (18570, remote port: 14550)
instance #1:
    GCS heartbeat valid
    msgid: 0, Rate: 1.0 Hz, last 0.10s ago
    transport protocol: UDP (14580, remote port: 14540)
"""
        self.assertFalse(gcs_heartbeat_valid(status))


if __name__ == "__main__":
    unittest.main()
