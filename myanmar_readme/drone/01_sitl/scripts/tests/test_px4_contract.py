import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from px4_contract import CONTROL_TOPICS, SIMULATOR_TOPICS, dds_topics, inspect_px4


class PX4ContractTests(unittest.TestCase):
    def fixture(self, root):
        build = root / "build/px4_sitl_default"
        (build / "bin").mkdir(parents=True)
        (build / "bin/px4").touch()
        (build / "uORB/topics").mkdir(parents=True)
        topics = set(CONTROL_TOPICS).union(*(set(v) for v in SIMULATOR_TOPICS.values()))
        (build / "uORB/topics/test.h").write_text("\n".join(f"ORB_DECLARE({topic});" for topic in topics))
        (build / "boardconfig").write_text("CONFIG_MODULES_SIMULATION_PWM_OUT_SIM=y\nCONFIG_MODULES_SIMULATION_SIMULATOR_MAVLINK=y\n")
        (build / "parameters.json").write_text(json.dumps({"parameters": [{"name": "CA_ROTOR_COUNT", "min": 0, "max": 12}]}))
        return build

    def test_dds_publications_and_multi_subscriptions_remain_distinct(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "dds.yaml"
            path.write_text("publications:\n  - topic: /fmu/out/vehicle_status\n    type: px4_msgs::msg::VehicleStatus\nsubscriptions_multi:\n  - topic: /fmu/in/vehicle_command\n    type: px4_msgs::msg::VehicleCommand\n")
            result = dds_topics(path)
            self.assertIn("/fmu/out/vehicle_status", result["publications"])
            self.assertIn("/fmu/in/vehicle_command", result["subscriptions_multi"])
            self.assertEqual(result["subscriptions"], {})

    def test_generated_alias_topics_and_parameters_are_checked(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            build = self.fixture(root)
            with patch("px4_contract.subprocess.run", return_value=SimpleNamespace(stdout="v1.17.0-23-gabcdef\n")):
                report = inspect_px4(root, {"CA_ROTOR_COUNT": 6})
                self.assertTrue(report["compatible"], report["errors"])
                self.assertFalse(report["dds_runtime_tested"])
                self.assertFalse(report["dds_module_in_build"])
                (build / "uORB/topics/test.h").write_text("ORB_DECLARE(sensor_accel);\n")
                bad = inspect_px4(root, {"CA_ROTOR_COUNT": 13, "UNKNOWN_PARAM": 1})
                self.assertFalse(bad["compatible"])
                self.assertIn("actuator_outputs_sim", bad["missing_uorb_topics"])
                self.assertTrue(any("exceeds" in error for error in bad["errors"]))
                self.assertTrue(any("UNKNOWN_PARAM" in error for error in bad["errors"]))

    def test_incompatible_px4_release_is_not_reported_as_supported(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self.fixture(root)
            with patch("px4_contract.subprocess.run", return_value=SimpleNamespace(stdout="v1.18.0\n")):
                self.assertFalse(inspect_px4(root)["compatible"])

    def test_build_revision_is_reported_separately_from_checkout(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            build = self.fixture(root)
            header = build / "src/lib/version/build_git_version.h"
            header.parent.mkdir(parents=True)
            header.write_text('#define PX4_GIT_TAG_STR "v1.17.0-20-gold"\n#define PX4_GIT_VERSION_STR "oldhash"\n')
            with patch("px4_contract.subprocess.run", return_value=SimpleNamespace(stdout="v1.17.0-23-gnew\n")):
                report = inspect_px4(root)
                self.assertTrue(report["compatible"])
                self.assertEqual(report["px4_build_commit"], "oldhash")
                self.assertTrue(any("runtime validation" in warning for warning in report["warnings"]))
                header.write_text('#define PX4_GIT_TAG_STR "v1.18.0"\n')
                self.assertFalse(inspect_px4(root)["compatible"])

    def test_old_mavlink_schema_without_extensions_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self.fixture(root)
            with patch("px4_contract.subprocess.run", return_value=SimpleNamespace(stdout="v1.17.0\n")), patch("px4_contract.mavlink2.MAVLink_odometry_message", SimpleNamespace(fieldnames=["time_usec"])):
                result = inspect_px4(root)
                self.assertFalse(result["compatible"])
                self.assertTrue(any("ODOMETRY schema" in error for error in result["errors"]))


if __name__ == "__main__":
    unittest.main()
