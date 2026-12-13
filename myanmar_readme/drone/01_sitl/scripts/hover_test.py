"""Arm, take off, measure PX4 hover against MuJoCo truth, then land.

Run through run_px4_sitl.sh --hover-test so commands address the local SITL
instance started by that runner. No standalone Python flight controller is used.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import subprocess
import time
from pathlib import Path

import mujoco
import numpy as np
from pymavlink import mavutil

from sitl_transport import MODEL_PATH, SITLTransport
from adapter_config import DroneAdapterConfig
from frame_conversion import ENU_TO_NED


LIMITS = {
    "max_altitude_error_m": 0.20,
    "max_horizontal_error_m": 0.25,
    "max_tilt_deg": 5.0,
    "max_speed_mps": 0.30,
}
FIELDS = (
    "time_s", "phase", "x_m", "y_m", "z_m", "vx_mps", "vy_mps", "vz_mps",
    "roll_deg", "pitch_deg", "yaw_deg", "fl_n", "fr_n", "rl_n", "rr_n",
    "px4_north_m", "px4_east_m", "px4_down_m",
)


def summarize(samples: list[dict], target: np.ndarray, motor_columns=("fl_n", "fr_n", "rl_n", "rr_n")) -> dict:
    if not samples:
        return {"passed": False, "reason": "No samples in measurement window"}
    position = np.array([[row[k] for k in ("x_m", "y_m", "z_m")] for row in samples])
    velocity = np.array([[row[k] for k in ("vx_mps", "vy_mps", "vz_mps")] for row in samples])
    error = position - target
    altitude_error = error[:, 2]
    tilt = np.array([[row[k] for k in ("roll_deg", "pitch_deg")] for row in samples])
    metrics = {
        "duration_s": samples[-1]["time_s"] - samples[0]["time_s"],
        "sample_count": len(samples),
        "max_altitude_error_m": float(np.max(np.abs(altitude_error))),
        "altitude_rmse_m": float(np.sqrt(np.mean(altitude_error ** 2))),
        "max_horizontal_error_m": float(np.max(np.linalg.norm(error[:, :2], axis=1))),
        "max_tilt_deg": float(np.max(np.abs(tilt))),
        "max_speed_mps": float(np.max(np.linalg.norm(velocity, axis=1))),
        "mean_motor_thrust_n": {
            column.removesuffix("_n"): float(np.mean([row[column] for row in samples]))
            for column in motor_columns
        },
    }
    metrics["passed"] = all(metrics[key] <= limit for key, limit in LIMITS.items())
    return metrics


def run_test(args) -> int:
    args.output_dir.mkdir(parents=True, exist_ok=True)
    config = DroneAdapterConfig.from_json(args.config) if args.config else DroneAdapterConfig()
    model_path = Path(args.model or config.model_path or MODEL_PATH)
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    body_id = model.body(config.body_name).id
    motor_columns = tuple(f"{name.removeprefix('thrust_')}_n" for name in config.actuator_names)
    fields = (*FIELDS[:11], *motor_columns, *FIELDS[-3:])
    client = mavutil.mavlink_connection(
        "udpin:127.0.0.1:14540", source_system=245, source_component=190,
    )
    transport = None
    rows = []
    acknowledgments = []
    sensor_faults = []
    local_position = (math.nan,) * 3
    heartbeat_seen = False
    landed = False
    armed = False
    phase = "startup"
    phase_started = 0.0
    next_heartbeat = 0.0
    next_command = 0.0
    next_sample = 0.0
    next_report = 0.0
    target = None
    ground_z = None
    completed = False
    failure = None
    uorb_observed = {}
    takeoff_latitude, takeoff_longitude = args.latitude, args.longitude
    started_wall = time.monotonic()

    def command(command_id, *parameters):
        client.mav.command_long_send(1, 1, command_id, 0, *(list(parameters) + [0.0] * (7 - len(parameters))))
        print(f"Command {command_id} at t={data.time:.2f}s", flush=True)

    def transition(name):
        nonlocal phase, phase_started, next_command
        phase, phase_started, next_command = name, float(data.time), 0.0
        print(f"Phase: {phase} at t={data.time:.2f}s", flush=True)

    try:
        transport = SITLTransport(
            model, data, origin_latitude_deg=args.latitude,
            origin_longitude_deg=args.longitude, origin_altitude_m=args.altitude,
            adapter_config=config,
        )
        adapter = transport.adapter
        world_to_enu = ENU_TO_NED @ adapter.world_to_ned

        def position():
            address = adapter.qpos_address
            return world_to_enu @ data.qpos[address:address + 3]

        def velocity():
            address = adapter.dof_address
            return world_to_enu @ data.qvel[address:address + 3]

        while data.time < 180 and time.monotonic() - started_wall < 240:
            wall_now = time.monotonic()
            if wall_now >= next_heartbeat:
                client.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
                )
                next_heartbeat = wall_now + 1.0
            for _ in range(256):
                message = client.recv_match(blocking=False)
                if message is None:
                    break
                if message.get_srcSystem() != 1 or message.get_srcComponent() != 1:
                    continue
                kind = message.get_type()
                if kind == "HEARTBEAT":
                    if message.autopilot != mavutil.mavlink.MAV_AUTOPILOT_PX4:
                        raise RuntimeError("Expected PX4 SITL heartbeat")
                    heartbeat_seen = True
                    armed = bool(message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif kind == "COMMAND_ACK":
                    acknowledgments.append({"time_s": float(data.time), "command": int(message.command), "result": int(message.result)})
                    print(f"ACK command={message.command} result={message.result}", flush=True)
                elif kind == "LOCAL_POSITION_NED":
                    local_position = (message.x, message.y, message.z)
                elif kind == "EXTENDED_SYS_STATE":
                    landed = message.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                elif kind == "STATUSTEXT" and "BARO" in message.text and "failed" in message.text:
                    sensor_faults.append({"time_s": float(data.time), "text": message.text})

            sim_now = float(data.time)
            elapsed = sim_now - phase_started
            if phase == "startup" and sim_now >= 8.0 and heartbeat_seen:
                ground_z = float(position()[2])
                target = position().copy()
                target[2] += args.height
                gps = adapter.sensor_payload(args.latitude, args.longitude, args.altitude)
                takeoff_latitude, takeoff_longitude = gps.latitude_deg, gps.longitude_deg
                transition("arming")
            elif phase == "arming":
                if armed and transport.last_actuator_armed:
                    transition("takeoff")
                elif elapsed > 25.0:
                    raise RuntimeError("PX4 did not arm within 25 simulation seconds")
                elif sim_now >= next_command:
                    command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
                    next_command = sim_now + 2.0
            elif phase == "takeoff":
                if sim_now >= next_command:
                    command(
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 0.0,
                        math.nan, takeoff_latitude, takeoff_longitude, args.altitude + target[2],
                    )
                    next_command = sim_now + 5.0
                if abs(float(position()[2]) - target[2]) < 0.25:
                    transition("settling")
                elif elapsed > 25.0:
                    raise RuntimeError("Takeoff did not reach target altitude")
            elif phase == "settling" and elapsed >= args.settle_seconds:
                transition("hover")
            elif phase == "hover" and elapsed >= args.hover_seconds:
                transition("disturbance" if args.disturbance_newtons else "landing")
            elif phase == "disturbance" and elapsed >= 0.5:
                transition("recovery")
            elif phase == "recovery" and elapsed >= 15.0:
                transition("landing")
            elif phase == "landing":
                if landed and float(position()[2]) < ground_z + 0.1:
                    transition("disarming")
                elif elapsed > 30.0:
                    raise RuntimeError("Landing did not complete")
                elif sim_now >= next_command:
                    command(mavutil.mavlink.MAV_CMD_NAV_LAND, 0.0, 0.0, 0.0, math.nan, math.nan, math.nan, math.nan)
                    next_command = sim_now + 5.0
            elif phase == "disarming":
                if not armed and not transport.last_actuator_armed:
                    completed = True
                    break
                elif elapsed > 10.0:
                    raise RuntimeError("PX4 did not disarm after landing")
                elif sim_now >= next_command:
                    command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0)
                    next_command = sim_now + 2.0

            data.xfrc_applied[body_id, :] = 0.0
            if phase == "disturbance":
                data.xfrc_applied[body_id, :3] = world_to_enu.T @ np.array([args.disturbance_newtons, 0, 0])
            applied = transport.step_once(real_time_sync=True)
            if phase not in ("startup", "arming", "landing", "disarming"):
                if not transport.last_actuator_armed or transport.actuator_timed_out:
                    raise RuntimeError("Actuator stream disarmed or timed out during flight")
                if np.linalg.norm(position()[:2] - target[:2]) > 5 or float(position()[2]) - ground_z > 8:
                    raise RuntimeError("Flight left the test volume")
            if data.time >= next_sample:
                mujoco.mj_forward(model, data)
                rotation = adapter.world_to_ned @ data.xmat[body_id].reshape(3, 3) @ adapter.body_to_frd.T
                angles = (
                    math.degrees(math.atan2(rotation[2, 1], rotation[2, 2])),
                    math.degrees(math.asin(float(np.clip(-rotation[2, 0], -1, 1)))),
                    math.degrees(math.atan2(rotation[1, 0], rotation[0, 0])),
                )
                values = (
                    float(data.time), phase, *map(float, position()),
                    *map(float, velocity()), *angles,
                    *(applied[name] for name in config.actuator_names),
                    *local_position,
                )
                rows.append(dict(zip(fields, values)))
                next_sample += 0.05
                if data.time >= next_report:
                    print(f"t={data.time:.1f}s {phase} xyz={position().round(3)} tilt={np.round(angles[:2], 2)}", flush=True)
                    next_report += 2.0
        if not completed:
            raise RuntimeError("Flight test exceeded its time limit")
    except (RuntimeError, OSError) as exc:
        failure = str(exc)
        print(f"FAIL: {failure}", flush=True)
        if args.px4_bin:
            for topic in ("failsafe_flags", "health_report", "vehicle_status", "estimator_status_flags", "vehicle_imu", "vehicle_magnetometer"):
                try:
                    diagnostic = subprocess.run([str(args.px4_bin / "px4-listener"), topic, "-n", "1"], capture_output=True, text=True, timeout=3)
                    print(diagnostic.stdout + diagnostic.stderr, flush=True)
                except (OSError, subprocess.SubprocessError) as diagnostic_error:
                    print(f"Could not read uORB {topic}: {diagnostic_error}", flush=True)
    finally:
        # The runner stops its own PX4 process when this test returns.
        if completed and args.px4_bin:
            topics = ["sensor_accel", "sensor_gyro", "sensor_baro", "sensor_mag", "sensor_gps", "actuator_motors", "actuator_outputs_sim", "vehicle_attitude", "vehicle_local_position", "vehicle_command_ack"]
            if config.rangefinder_sensor:
                topics.append("distance_sensor")
            if config.publish_vision_odometry:
                topics.append("vehicle_visual_odometry")
            snapshots = []
            daemon_log = args.output_dir / "px4.log"
            for topic in topics:
                start = daemon_log.stat().st_size if daemon_log.exists() else 0
                try:
                    diagnostic = subprocess.run([str(args.px4_bin / "px4-listener"), topic, "-n", "1"], capture_output=True, text=True, timeout=3)
                    text = diagnostic.stdout + diagnostic.stderr
                    if not text and daemon_log.exists():
                        with daemon_log.open("rb") as stream:
                            stream.seek(start)
                            text = stream.read().decode(errors="replace")
                    snapshots.append(f"\n=== {topic} ===\n{text}")
                    uorb_observed[topic] = "timestamp:" in text and "never published" not in text.lower()
                except (OSError, subprocess.SubprocessError) as diagnostic_error:
                    snapshots.append(f"\n=== {topic} ===\n{diagnostic_error}\n")
                    uorb_observed[topic] = False
            (args.output_dir / "uorb_snapshot.txt").write_text("".join(snapshots))
        if transport is not None:
            transport.close()
        client.close()
        with (args.output_dir / "trajectory.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)

    hover = summarize([row for row in rows if row["phase"] == "hover"], target, motor_columns) if target is not None else {"passed": False}
    recovery_rows = [row for row in rows if row["phase"] == "recovery"]
    recovery = None
    if recovery_rows:
        cutoff = recovery_rows[-1]["time_s"] - 5.0
        recovery = summarize([row for row in recovery_rows if row["time_s"] >= cutoff], target, motor_columns)
    result = {
        "passed": completed and hover["passed"] and (recovery is None or recovery["passed"]) and not sensor_faults,
        "failure": failure, "completed_land_and_disarm": completed,
        "model_path": str(model_path), "ground_z_m": ground_z,
        "model_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest(),
        "adapter_config_path": str(args.config) if args.config else None,
        "actuator_channels": {r.actuator: r.channel for r in config.rotors},
        "model_mass_kg": float(model.body_subtreemass[body_id]),
        "physics_timestep_s": float(model.opt.timestep),
        "target_enu_m": target.tolist() if target is not None else None,
        "hover_requested_seconds": args.hover_seconds,
        "limits": LIMITS, "hover": hover, "recovery_last_5_seconds": recovery,
        "disturbance_newtons": args.disturbance_newtons,
        "barometer_noise_std_pa": transport.barometer_noise_std_pa if transport else None,
        "sensor_faults": sensor_faults,
        "uorb_topics_observed": uorb_observed,
        "command_acknowledgments": acknowledgments,
        "wall_seconds": time.monotonic() - started_wall,
    }
    (args.output_dir / "metrics.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result["passed"] else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--height", type=float, default=2.0)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--px4-bin", type=Path, help="optional local PX4 CLI directory for failure diagnostics")
    parser.add_argument("--hover-seconds", type=float, default=30.0)
    parser.add_argument("--settle-seconds", type=float, default=8.0)
    parser.add_argument("--disturbance-newtons", type=float, default=0.0)
    parser.add_argument("--latitude", type=float, default=16.8661)
    parser.add_argument("--longitude", type=float, default=96.1951)
    parser.add_argument("--altitude", type=float, default=50.0)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.height < 5 or args.hover_seconds < 5 or args.settle_seconds < 0 or not 0 <= args.disturbance_newtons <= 5:
        parser.error("height must be in (0, 5), hover >= 5s, settling >= 0s, and disturbance in [0, 5] N")
    return run_test(args)


if __name__ == "__main__":
    raise SystemExit(main())
