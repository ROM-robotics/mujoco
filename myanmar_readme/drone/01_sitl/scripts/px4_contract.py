"""Inspect the local PX4 v1.17 build's simulator and optional DDS contracts."""

from __future__ import annotations

import argparse
import json
import re
import subprocess
from pathlib import Path

import mujoco
from pymavlink.dialects.v20 import common as mavlink2

try:
    from .adapter_config import DroneAdapterConfig
    from .drone_adapter import MuJoCoPX4Adapter
except ImportError:
    from adapter_config import DroneAdapterConfig
    from drone_adapter import MuJoCoPX4Adapter


SIMULATOR_TOPICS = {
    "HIL_SENSOR": ["sensor_accel", "sensor_accel_fifo", "sensor_gyro", "sensor_gyro_fifo", "sensor_mag", "sensor_baro"],
    "HIL_GPS": ["sensor_gps"],
    "HIL_STATE_QUATERNION": ["vehicle_attitude_groundtruth", "vehicle_angular_velocity_groundtruth", "vehicle_local_position_groundtruth", "vehicle_global_position_groundtruth"],
    "HIL_ACTUATOR_CONTROLS": ["actuator_motors", "actuator_outputs_sim", "vehicle_status"],
    "DISTANCE_SENSOR": ["distance_sensor"],
    "ODOMETRY": ["vehicle_visual_odometry"],
}
CONTROL_TOPICS = ("vehicle_imu", "sensor_combined", "vehicle_attitude", "vehicle_local_position", "vehicle_global_position", "vehicle_command", "vehicle_command_ack")
REQUIRED_FIELDS = {
    "HIL_SENSOR": {"time_usec", "xacc", "yacc", "zacc", "xgyro", "ygyro", "zgyro", "xmag", "ymag", "zmag", "abs_pressure", "pressure_alt", "temperature", "fields_updated"},
    "HIL_GPS": {"time_usec", "fix_type", "lat", "lon", "alt", "eph", "epv", "vel", "vn", "ve", "vd", "cog", "satellites_visible"},
    "HIL_STATE_QUATERNION": {"time_usec", "attitude_quaternion", "rollspeed", "pitchspeed", "yawspeed", "lat", "lon", "alt", "vx", "vy", "vz", "xacc", "yacc", "zacc"},
    "HIL_ACTUATOR_CONTROLS": {"time_usec", "controls", "mode", "flags"},
    "DISTANCE_SENSOR": {"time_boot_ms", "min_distance", "max_distance", "current_distance", "type", "id", "orientation", "covariance", "signal_quality"},
    "ODOMETRY": {"time_usec", "frame_id", "child_frame_id", "x", "y", "z", "q", "vx", "vy", "vz", "pose_covariance", "velocity_covariance", "reset_counter", "estimator_type", "quality"},
}


def dds_topics(path: Path) -> dict:
    result = {"publications": {}, "subscriptions": {}, "subscriptions_multi": {}}
    if not path.exists():
        return result
    section, topic = None, None
    for line in path.read_text().splitlines():
        match = re.fullmatch(r"([a-z_]+):\s*", line)
        if match:
            section = match.group(1)
            continue
        match = re.match(r"\s*- topic:\s*(\S+)", line)
        if match:
            topic = match.group(1)
            continue
        match = re.match(r"\s*type:\s*(\S+)", line)
        if match and section in result and topic:
            result[section][topic] = match.group(1)
            topic = None
    return result


def inspect_px4(directory: Path, parameters: dict | None = None) -> dict:
    directory = directory.resolve()
    build = directory / "build/px4_sitl_default"
    errors = []
    warnings = []
    try:
        version = subprocess.run(["git", "-C", str(directory), "describe", "--tags", "--match", "v[0-9]*", "--always"], capture_output=True, text=True, timeout=5, check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        version = "unknown"
    if not version.startswith("v1.17."):
        errors.append(f"expected a PX4 v1.17 checkout, found {version}")
    build_version, build_commit = "unknown", "unknown"
    header = build / "src/lib/version/build_git_version.h"
    if header.exists():
        for field, variable in (("PX4_GIT_TAG_STR", "version"), ("PX4_GIT_VERSION_STR", "commit")):
            match = re.search(rf'#define {field}\s+"([^"]+)"', header.read_text())
            if match:
                if variable == "version":
                    build_version = match.group(1)
                else:
                    build_commit = match.group(1)
        if not build_version.startswith("v1.17."):
            errors.append(f"generated build metadata is not PX4 v1.17: {build_version}")
        elif build_version != version:
            warnings.append(f"checkout is {version}, generated build metadata is {build_version}; runtime validation applies to the built binary")
    else:
        warnings.append("build_git_version.h is unavailable; compiled revision was not verified")
    if not mujoco.__version__.startswith("4.1."):
        errors.append(f"expected MuJoCo 4.1.x, found {mujoco.__version__}")
    if not (build / "bin/px4").is_file():
        errors.append("px4_sitl_default binary is missing")
    board = (build / "boardconfig").read_text() if (build / "boardconfig").exists() else ""
    for option in ("CONFIG_MODULES_SIMULATION_PWM_OUT_SIM=y", "CONFIG_MODULES_SIMULATION_SIMULATOR_MAVLINK=y"):
        if option not in board:
            errors.append(f"build is missing {option}")
    topics = set()
    for header in (build / "uORB/topics").glob("*.h"):
        topics.update(re.findall(r"ORB_DECLARE\((\w+)\)", header.read_text()))
    required_topics = set(CONTROL_TOPICS).union(*(set(value) for value in SIMULATOR_TOPICS.values()))
    missing_topics = sorted(required_topics - topics)
    errors.extend(f"missing generated uORB topic: {topic}" for topic in missing_topics)
    schema = {}
    for name in SIMULATOR_TOPICS:
        cls = getattr(mavlink2, f"MAVLink_{name.lower()}_message", None)
        schema[name] = list(cls.fieldnames) if cls else []
        if cls is None:
            errors.append(f"PyMAVLink common v2 schema is missing {name}")
        else:
            missing_fields = REQUIRED_FIELDS[name] - set(cls.fieldnames)
            if missing_fields:
                errors.append(f"{name} schema is missing required fields: {', '.join(sorted(missing_fields))}")
    parameter_path = build / "parameters.json"
    parameter_errors = []
    if parameters is not None:
        if not parameter_path.is_file():
            parameter_errors.append("generated parameters.json is missing")
        else:
            definitions = {p["name"]: p for p in json.loads(parameter_path.read_text())["parameters"]}
            for name, value in parameters.items():
                metadata = definitions.get(name)
                if metadata is None:
                    parameter_errors.append(f"unknown PX4 parameter {name}")
                elif value < metadata.get("min", float("-inf")) or value > metadata.get("max", float("inf")):
                    parameter_errors.append(f"{name}={value} exceeds the PX4 parameter limits")
    errors.extend(parameter_errors)
    return dict(
        compatible=not errors, errors=errors, warnings=warnings,
        px4_directory=str(directory), px4_checkout_version=version,
        px4_build_version=build_version, px4_build_commit=build_commit,
        mujoco_version=mujoco.__version__, mavlink_wire_version="2.0",
        simulator_message_to_uorb=SIMULATOR_TOPICS, missing_uorb_topics=missing_topics,
        control_topics=list(CONTROL_TOPICS), mavlink_schema=schema,
        parameters_checked=parameters is not None,
        dds_source_topics=dds_topics(directory / "src/modules/uxrce_dds_client/dds_topics.yaml"),
        dds_runtime_tested=False,
        dds_module_in_build="CONFIG_MODULES_UXRCE_DDS_CLIENT=y" in board,
        scope="Local source/build metadata check; run SITL integration/hover tests to validate runtime behavior.",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, default=Path("/home/mr_robot/Desktop/PX4-Autopilot"))
    parser.add_argument("--config", type=Path)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    config = DroneAdapterConfig.from_json(args.config) if args.config else DroneAdapterConfig()
    model_path = args.model or config.model_path
    parameters = None
    if model_path:
        model = mujoco.MjModel.from_xml_path(str(model_path))
        parameters = MuJoCoPX4Adapter(model, mujoco.MjData(model), config).px4_parameters()
    result = inspect_px4(args.px4_dir, parameters)
    text = json.dumps(result, indent=2) + "\n"
    if args.output:
        args.output.write_text(text)
    print(text, end="")
    return 0 if result["compatible"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
