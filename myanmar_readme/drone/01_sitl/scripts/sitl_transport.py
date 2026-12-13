"""MAVLink SITL transport bridge for MuJoCo and PX4."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import mujoco
import numpy as np
from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mavlink2

try:
    from .adapter_config import DroneAdapterConfig
    from .drone_adapter import MuJoCoPX4Adapter
    from .mujoco_px4_conversion import (
        PX4HILSensorPayload,
        PX4HILActuatorPayload,
    )
except ImportError:
    from adapter_config import DroneAdapterConfig
    from drone_adapter import MuJoCoPX4Adapter
    from mujoco_px4_conversion import (
        PX4HILSensorPayload,
        PX4HILActuatorPayload,
    )


SITL_DIRECTORY = Path(__file__).resolve().parents[1]
DRONE_DIRECTORY = SITL_DIRECTORY.parent
LOCAL_MODEL_PATH = SITL_DIRECTORY / "box_frame_catchy_drone.xml"
PARENT_MODEL_PATH = DRONE_DIRECTORY / "box_frame_catchy_drone.xml"
MODEL_PATH = LOCAL_MODEL_PATH if LOCAL_MODEL_PATH.exists() else PARENT_MODEL_PATH

MAV_MODE_FLAG_SAFETY_ARMED = 128
SENSOR_SEND_INTERVAL_SECONDS = 0.004
ACTUATOR_TIMEOUT_SECONDS = 0.5
CONNECTION_TIMEOUT_SECONDS = 15.0
BAROMETER_NOISE_STD_PA = 0.1
MAGNETOMETER_NOISE_STD_TESLA = 1e-8
# Accelerometer, gyro, magnetometer, absolute pressure, pressure altitude and
# temperature. No differential-pressure/airspeed sensor is claimed for a quad.
HIL_SENSOR_UPDATED_FIELDS = 0x1BFF


def clamp_int16(value: int) -> int:
    return max(-32768, min(32767, int(value)))


def clamp_uint16(value: int) -> int:
    return max(0, min(65535, int(value)))


class SITLTransport:
    """Send MuJoCo HIL sensors and receive PX4 HIL actuator controls."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        connection_string: str = "tcpin:0.0.0.0:4560",
        origin_latitude_deg: float = 16.8661,
        origin_longitude_deg: float = 96.1951,
        origin_altitude_m: float = 50.0,
        actuator_timeout_seconds: float = ACTUATOR_TIMEOUT_SECONDS,
        connection_timeout_seconds: float = CONNECTION_TIMEOUT_SECONDS,
        barometer_noise_std_pa: float = BAROMETER_NOISE_STD_PA,
        magnetometer_noise_std_tesla: float = MAGNETOMETER_NOISE_STD_TESLA,
        adapter_config: DroneAdapterConfig | None = None,
        target_system: int = 1,
        target_component: int = 1,
        imu_hz: float = 250.0,
        gps_hz: float = 10.0,
        state_hz: float = 50.0,
    ) -> None:
        if not all(np.isfinite(value) and value > 0 for value in (actuator_timeout_seconds, connection_timeout_seconds, imu_hz, gps_hz, state_hz)):
            raise ValueError("transport timeouts must be positive")
        if max(imu_hz, gps_hz, state_hz) * model.opt.timestep > 1 + 1e-9:
            raise ValueError("sensor rates cannot exceed the physics step rate")
        if max(gps_hz, state_hz) > imu_hz:
            raise ValueError("GPS and ground-truth rates cannot exceed the IMU send rate")
        if type(target_system) is not int or type(target_component) is not int or not 1 <= target_system <= 255 or not 1 <= target_component <= 255:
            raise ValueError("PX4 system/component IDs must be in [1, 255]")
        if not all(np.isfinite(v) for v in (origin_latitude_deg, origin_longitude_deg, origin_altitude_m)) or not -89.9 <= origin_latitude_deg <= 89.9 or not -180 <= origin_longitude_deg <= 180:
            raise ValueError("GPS origin must be finite with latitude in [-89.9, 89.9] and longitude in [-180, 180]")
        if not np.isfinite(barometer_noise_std_pa) or barometer_noise_std_pa < 0:
            raise ValueError("barometer noise must be finite and non-negative")
        if not np.isfinite(magnetometer_noise_std_tesla) or magnetometer_noise_std_tesla < 0:
            raise ValueError("magnetometer noise must be finite and non-negative")
        self.model = model
        self.data = data
        self.adapter = MuJoCoPX4Adapter(model, data, adapter_config)
        self.target_system, self.target_component = target_system, target_component
        self.sensor_interval = 1.0 / imu_hz
        self.gps_interval, self.state_interval = 1.0 / gps_hz, 1.0 / state_hz
        self.last_gps_send_time = -self.gps_interval
        self.last_state_send_time = -self.state_interval
        self.last_step_time = float(data.time)
        self.next_sensor_time = self.next_gps_time = self.next_state_time = float(data.time)
        self.connection_string = connection_string
        self.origin_latitude_deg = origin_latitude_deg
        self.origin_longitude_deg = origin_longitude_deg
        self.origin_altitude_m = origin_altitude_m
        self.actuator_timeout_seconds = actuator_timeout_seconds
        self.connection_timeout_seconds = connection_timeout_seconds
        self.barometer_noise_std_pa = barometer_noise_std_pa
        self.magnetometer_noise_std_tesla = magnetometer_noise_std_tesla
        self.sensor_rng = np.random.default_rng(0)
        self.last_actuator_payload: PX4HILActuatorPayload | None = None
        self.last_actuator_received_at: float | None = None
        self.last_actuator_armed = False
        self.actuator_timed_out = False
        self.connection = self._connect_with_retry(connection_string)
        self.started_at = time.monotonic()
        self.last_sensor_send_time = -self.sensor_interval

    def _connect_with_retry(
        self,
        connection_string: str,
        retries: int = 40,
        retry_interval_seconds: float = 0.25,
    ):
        last_error: Exception | None = None
        for attempt in range(retries):
            try:
                connection = mavutil.mavlink_connection(
                    connection_string, source_system=42, source_component=100,
                )
                # Avoid process-global MAVLINK20 environment/dialect changes.
                # The v2 parser also accepts incoming MAVLink 1 frames.
                connection.mav = mavlink2.MAVLink(connection, srcSystem=42, srcComponent=100)
                connection.mav.robust_parsing = True
                print(
                    f"SITL transport ready: {connection_string}; waiting for PX4 actuator stream",
                    flush=True,
                )
                return connection
            except (ConnectionRefusedError, OSError) as exc:
                last_error = exc
                if attempt + 1 < retries:
                    time.sleep(retry_interval_seconds)
        raise ConnectionError(
            f"could not connect to PX4 SITL transport {connection_string}"
        ) from last_error

    def close(self) -> None:
        self.adapter.stop()
        self.connection.close()

    def send_hil_sensor_payload(
        self,
        payload: PX4HILSensorPayload,
        include_gps: bool = True,
        include_ground_truth: bool = True,
    ) -> None:
        acceleration = payload.accelerometer_frd_mps2
        gyro = payload.gyroscope_frd_radps
        # Keep the single-magnetometer sensor voter alive while stationary.
        magnetic = (np.asarray(payload.magnetometer_frd_tesla) + self.sensor_rng.normal(0.0, self.magnetometer_noise_std_tesla, 3)) * 1e4
        # A perfectly constant, float32-quantized ideal pressure is classified
        # as a stuck sensor by PX4's DataValidator during steady hover. Model a
        # small, reproducible measurement noise (0.1 Pa is about 8 mm altitude).
        pressure_pa = float(payload.barometer_pressure_pa) + float(
            self.sensor_rng.normal(0.0, self.barometer_noise_std_pa)
        )

        self.connection.mav.hil_sensor_send(
            time_usec=payload.time_usec,
            xacc=float(acceleration[0]),
            yacc=float(acceleration[1]),
            zacc=float(acceleration[2]),
            xgyro=float(gyro[0]),
            ygyro=float(gyro[1]),
            zgyro=float(gyro[2]),
            xmag=float(magnetic[0]),
            ymag=float(magnetic[1]),
            zmag=float(magnetic[2]),
            abs_pressure=pressure_pa / 100.0,
            diff_pressure=0.0,
            pressure_alt=float(payload.barometer_altitude_m),
            temperature=25.0,
            fields_updated=HIL_SENSOR_UPDATED_FIELDS,
        )

        velocity_north, velocity_east, velocity_down = payload.velocity_ned_mps
        if include_gps:
            self._send_gps(payload)
        if not include_ground_truth:
            return

        quaternion = payload.attitude_quaternion_ned_frd_wxyz
        roll_speed, pitch_speed, yaw_speed = gyro
        self.connection.mav.hil_state_quaternion_send(
            time_usec=payload.time_usec,
            attitude_quaternion=[float(value) for value in quaternion],
            rollspeed=float(roll_speed), pitchspeed=float(pitch_speed), yawspeed=float(yaw_speed),
            lat=int(round(payload.latitude_deg * 1e7)), lon=int(round(payload.longitude_deg * 1e7)),
            alt=int(round(payload.altitude_msl_m * 1000.0)),
            vx=clamp_int16(velocity_north * 100.0), vy=clamp_int16(velocity_east * 100.0), vz=clamp_int16(velocity_down * 100.0),
            # No wind/air model: do not label ground speed as true airspeed.
            ind_airspeed=0, true_airspeed=0,
            xacc=clamp_int16(acceleration[0] / 9.80665 * 1000.0),
            yacc=clamp_int16(acceleration[1] / 9.80665 * 1000.0),
            zacc=clamp_int16(acceleration[2] / 9.80665 * 1000.0),
        )

    def _send_gps(self, payload):
        velocity_north, velocity_east, velocity_down = payload.velocity_ned_mps
        horizontal_speed = float(np.hypot(velocity_north, velocity_east))
        course = 65535 if horizontal_speed < 0.01 else int(round(np.degrees(np.arctan2(velocity_east, velocity_north)) % 360 * 100)) % 36000
        self.connection.mav.hil_gps_send(
            time_usec=payload.time_usec,
            fix_type=3,
            lat=int(round(payload.latitude_deg * 1e7)),
            lon=int(round(payload.longitude_deg * 1e7)),
            alt=int(payload.altitude_msl_m * 1000.0),
            eph=20,
            epv=20,
            vel=clamp_uint16(horizontal_speed * 100.0),
            vn=clamp_int16(velocity_north * 100.0),
            ve=clamp_int16(velocity_east * 100.0),
            vd=clamp_int16(velocity_down * 100.0),
            cog=course,
            satellites_visible=10,
        )

    def build_and_send_hil_sensor_payload(self) -> PX4HILSensorPayload:
        payload = self.adapter.sensor_payload(
            self.origin_latitude_deg, self.origin_longitude_deg, self.origin_altitude_m,
        )
        now = float(self.data.time)
        gps_due = now + 1e-12 >= self.next_gps_time
        state_due = now + 1e-12 >= self.next_state_time
        self.send_hil_sensor_payload(payload, include_gps=gps_due, include_ground_truth=state_due)
        if gps_due:
            self.last_gps_send_time = now
            self.next_gps_time = self._advance_deadline(self.next_gps_time, now, self.gps_interval)
        if state_due:
            self.last_state_send_time = now
            self.next_state_time = self._advance_deadline(self.next_state_time, now, self.state_interval)
            self._send_optional_sensors(payload)
        return payload

    @staticmethod
    def _advance_deadline(deadline, now, interval):
        # Keep the requested average rate when a period is not an exact multiple
        # of the physics step. Skip missed periods after a large time jump.
        return deadline + max(1, int(np.floor((now - deadline + 1e-12) / interval)) + 1) * interval

    def _send_optional_sensors(self, payload):
        config = self.adapter.config
        if self.adapter.range_address is not None:
            distance = float(self.data.sensordata[self.adapter.range_address])
            valid = np.isfinite(distance) and config.range_min_m <= distance <= config.range_max_m
            measured = distance if valid else config.range_max_m + 0.01
            self.connection.mav.distance_sensor_send(
                time_boot_ms=int(self.data.time * 1000) & 0xFFFFFFFF,
                min_distance=int(round(config.range_min_m * 100)),
                max_distance=int(round(config.range_max_m * 100)),
                current_distance=clamp_uint16(round(measured * 100)),
                type=mavlink2.MAV_DISTANCE_SENSOR_LASER, id=0,
                orientation=mavlink2.MAV_SENSOR_ROTATION_PITCH_270,
                covariance=1, signal_quality=100 if valid else 1,
            )
        if config.publish_vision_odometry:
            # Explicit opt-in ideal vision model, with finite diagonal covariance.
            # It is independent of HIL_STATE_QUATERNION ground-truth topics.
            covariance = [0.0] * 21
            for index in (0, 6, 11, 15, 18, 20):
                covariance[index] = 0.01
            self.connection.mav.odometry_send(
                time_usec=payload.time_usec,
                frame_id=mavlink2.MAV_FRAME_LOCAL_NED,
                child_frame_id=mavlink2.MAV_FRAME_BODY_FRD,
                x=float(payload.position_ned_m[0]), y=float(payload.position_ned_m[1]), z=float(payload.position_ned_m[2]),
                q=payload.attitude_quaternion_ned_frd_wxyz.tolist(),
                # BODY_FRD child frame requires body-frame linear velocities.
                **self._vision_velocity_fields(payload),
                rollspeed=float(payload.gyroscope_frd_radps[0]), pitchspeed=float(payload.gyroscope_frd_radps[1]), yawspeed=float(payload.gyroscope_frd_radps[2]),
                pose_covariance=covariance, velocity_covariance=covariance,
                reset_counter=0, estimator_type=mavlink2.MAV_ESTIMATOR_TYPE_VISION, quality=100,
            )

    @staticmethod
    def _vision_velocity_fields(payload):
        try:
            from .frame_conversion import quaternion_to_rotation_matrix
        except ImportError:
            from frame_conversion import quaternion_to_rotation_matrix
        velocity = quaternion_to_rotation_matrix(payload.attitude_quaternion_ned_frd_wxyz).T @ payload.velocity_ned_mps
        return dict(vx=float(velocity[0]), vy=float(velocity[1]), vz=float(velocity[2]))

    def receive_hil_actuator_payload(
        self,
        timeout_seconds: float = 0.0,
    ) -> tuple[PX4HILActuatorPayload | None, bool]:
        """Drain queued controls, keeping the newest PX4 timestamp.

        Only the first read may wait. Bound the drain so a busy socket cannot
        prevent physics stepping or timeout checks.
        """
        payload = None
        armed = False
        newest_time = (
            self.last_actuator_payload.time_usec
            if self.last_actuator_payload is not None else -1
        )
        for index in range(256):
            message = self.connection.recv_match(
                type="HIL_ACTUATOR_CONTROLS",
                blocking=index == 0 and timeout_seconds > 0,
                # PyMAVLink checks timeout before reading, so timeout=0 can
                # discard a nonblocking poll even with bytes ready to read.
                timeout=timeout_seconds if index == 0 and timeout_seconds > 0 else None,
            )
            if message is None:
                break
            if hasattr(message, "get_srcSystem") and (
                message.get_srcSystem() != self.target_system or message.get_srcComponent() != self.target_component
            ):
                continue
            if int(message.time_usec) < newest_time:
                continue
            try:
                armed_candidate = bool(int(message.mode) & MAV_MODE_FLAG_SAFETY_ARMED)
                candidate = self.adapter.parse_controls(
                    int(message.time_usec), message.controls, armed=armed_candidate,
                )
            except ValueError:
                continue
            payload = candidate
            newest_time = payload.time_usec
            armed = armed_candidate
        return payload, armed

    def apply_latest_actuator_payload(
        self,
        timeout_seconds: float = 0.0,
    ) -> dict[str, float]:
        payload, armed = self.receive_hil_actuator_payload(timeout_seconds)
        now = time.monotonic()
        if payload is not None:
            if self.last_actuator_received_at is None or self.actuator_timed_out:
                print("PX4 actuator stream connected", flush=True)
            self.last_actuator_payload = payload
            self.last_actuator_received_at = now
            self.last_actuator_armed = armed
            self.actuator_timed_out = False

        if self.last_actuator_received_at is None:
            if now - self.started_at >= self.connection_timeout_seconds:
                raise TimeoutError("No PX4 actuator stream received before startup timeout")
        elif now - self.last_actuator_received_at >= self.actuator_timeout_seconds:
            if not self.actuator_timed_out:
                print("PX4 actuator stream timed out; motors stopped", flush=True)
            self.actuator_timed_out = True

        payload = self.last_actuator_payload
        if payload is None:
            return self.adapter.stop()

        return self.adapter.apply_controls(
            payload,
            armed=self.last_actuator_armed and not self.actuator_timed_out,
        )

    def step_once(self, real_time_sync: bool = True) -> dict[str, float]:
        loop_started = time.monotonic()
        if float(self.data.time) < self.last_step_time - 1e-9:
            self.adapter.stop()
            raise RuntimeError("MuJoCo time was reset; restart PX4 and the bridge together")
        self.last_step_time = float(self.data.time)
        mujoco.mj_forward(self.model, self.data)

        if float(self.data.time) + 1e-12 >= self.next_sensor_time:
            self.build_and_send_hil_sensor_payload()
            self.last_sensor_send_time = float(self.data.time)
            self.next_sensor_time = self._advance_deadline(self.next_sensor_time, float(self.data.time), self.sensor_interval)

        applied = self.apply_latest_actuator_payload()
        mujoco.mj_step(self.model, self.data)

        if real_time_sync:
            remaining = float(self.model.opt.timestep) - (
                time.monotonic() - loop_started
            )
            if remaining > 0.0:
                time.sleep(remaining)
        return applied

    def run(
        self,
        seconds: float,
        real_time_sync: bool = True,
    ) -> None:
        final_time = float(self.data.time) + seconds
        next_report_time = float(self.data.time) + 1.0
        while float(self.data.time) < final_time:
            applied = self.step_once(real_time_sync=real_time_sync)
            if self.data.time >= next_report_time:
                print(f"t={self.data.time:.2f}s " + " ".join(f"{name}={value:.3f}" for name, value in applied.items()))
                next_report_time += 1.0


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Bridge MuJoCo sensor state to PX4 SITL over MAVLink.",
    )
    parser.add_argument(
        "--connection",
        default="tcpin:0.0.0.0:4560",
        help="PyMAVLink connection string (default: tcpin:0.0.0.0:4560)",
    )
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--model", type=Path, help="MuJoCo XML path; overrides config model_path")
    parser.add_argument("--config", type=Path, help="portable drone adapter JSON")
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--system-id", type=int, default=1, help="PX4 MAV_SYS_ID to accept actuator commands from")
    parser.add_argument("--imu-hz", type=float, default=250.0)
    parser.add_argument("--gps-hz", type=float, default=10.0)
    parser.add_argument("--state-hz", type=float, default=50.0)
    parser.add_argument(
        "--no-real-time",
        action="store_true",
        help="step as fast as possible instead of matching MuJoCo timestep",
    )
    parser.add_argument("--latitude", type=float, default=16.8661)
    parser.add_argument("--longitude", type=float, default=96.1951)
    parser.add_argument("--altitude", type=float, default=50.0)
    args = parser.parse_args()

    config = DroneAdapterConfig.from_json(args.config) if args.config else DroneAdapterConfig()
    model = mujoco.MjModel.from_xml_path(str(args.model or config.model_path or MODEL_PATH))
    data = mujoco.MjData(model)
    transport = SITLTransport(
        model=model,
        data=data,
        connection_string=args.connection,
        origin_latitude_deg=args.latitude,
        origin_longitude_deg=args.longitude,
        origin_altitude_m=args.altitude,
        adapter_config=config, target_system=args.system_id,
        imu_hz=args.imu_hz, gps_hz=args.gps_hz, state_hz=args.state_hz,
    )
    try:
        if args.viewer:
            from mujoco import viewer as mj_viewer
            with mj_viewer.launch_passive(model, data) as viewer:
                next_render = 0.0
                while viewer.is_running():
                    with viewer.lock():
                        applied = transport.step_once(real_time_sync=not args.no_real_time)
                        transport.adapter.update_visuals(applied, transport.last_actuator_armed and not transport.actuator_timed_out)
                        mujoco.mj_forward(model, data)
                    if time.monotonic() >= next_render:
                        viewer.sync()
                        next_render = time.monotonic() + 1 / 60
        else:
            transport.run(seconds=args.seconds, real_time_sync=not args.no_real_time)
    finally:
        transport.close()


if __name__ == "__main__":
    main()
