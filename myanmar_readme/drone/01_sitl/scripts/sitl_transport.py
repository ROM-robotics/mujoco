"""UDP MAVLink SITL transport bridge for MuJoCo and PX4."""

from __future__ import annotations

import argparse
import time
from pathlib import Path
from typing import Iterable, Protocol

import mujoco
import numpy as np
from pymavlink import mavutil

try:
    from .mujoco_px4_conversion import (
        build_px4_hil_sensor_payload,
        parse_px4_hil_actuator_payload,
        apply_px4_hil_actuator_payload,
        PX4HILSensorPayload,
    )
except ImportError:
    from mujoco_px4_conversion import (
        build_px4_hil_sensor_payload,
        parse_px4_hil_actuator_payload,
        apply_px4_hil_actuator_payload,
        PX4HILSensorPayload,
    )


SITL_DIRECTORY = Path(__file__).resolve().parents[1]
DRONE_DIRECTORY = SITL_DIRECTORY.parent
LOCAL_MODEL_PATH = SITL_DIRECTORY / "box_frame_catchy_drone.xml"
PARENT_MODEL_PATH = DRONE_DIRECTORY / "box_frame_catchy_drone.xml"
MODEL_PATH = LOCAL_MODEL_PATH if LOCAL_MODEL_PATH.exists() else PARENT_MODEL_PATH

MAV_MODE_FLAG_SAFETY_ARMED = 128
SENSOR_SEND_INTERVAL_SECONDS = 0.005


def clamp_int16(value: int) -> int:
    return max(-32768, min(32767, int(value)))


def clamp_uint16(value: int) -> int:
    return max(0, min(65535, int(value)))


class MAVLinkMAVProtocol(Protocol):
    def hil_sensor_send(self, **kwargs: object) -> object: ...

    def hil_gps_send(self, **kwargs: object) -> object: ...

    def hil_state_quaternion_send(self, **kwargs: object) -> object: ...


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
    ) -> None:
        self.model = model
        self.data = data
        self.connection_string = connection_string
        self.origin_latitude_deg = origin_latitude_deg
        self.origin_longitude_deg = origin_longitude_deg
        self.origin_altitude_m = origin_altitude_m
        self.connection = self._connect_with_retry(connection_string)
        self.last_sensor_send_time = -SENSOR_SEND_INTERVAL_SECONDS

    def _connect_with_retry(
        self,
        connection_string: str,
        retries: int = 40,
        retry_interval_seconds: float = 0.25,
    ):
        last_error: Exception | None = None
        for attempt in range(retries):
            try:
                connection = mavutil.mavlink_connection(connection_string)
                print(
                    f"Connected to PX4 SITL transport: {connection_string}",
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
        self.connection.close()

    def send_hil_sensor_payload(
        self,
        payload: PX4HILSensorPayload,
        mavlink_source_system: int = 42,
        mavlink_source_component: int = 100,
    ) -> None:
        del mavlink_source_system
        del mavlink_source_component
        acceleration = payload.accelerometer_frd_mps2
        gyro = payload.gyroscope_frd_radps
        magnetic = np.asarray(payload.magnetometer_frd_tesla) * 1e4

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
            abs_pressure=float(payload.barometer_pressure_pa) / 100.0,
            diff_pressure=0.0,
            pressure_alt=float(payload.barometer_altitude_m),
            temperature=25.0,
            fields_updated=0xFFFF,
        )

        north_m, east_m, down_m = payload.position_ned_m
        velocity_north, velocity_east, velocity_down = payload.velocity_ned_mps
        self.connection.mav.hil_gps_send(
            time_usec=payload.time_usec,
            fix_type=3,
            lat=int(payload.latitude_deg * 1e7),
            lon=int(payload.longitude_deg * 1e7),
            alt=int(payload.altitude_msl_m * 1000.0),
            eph=20,
            epv=20,
            vel=clamp_uint16(np.linalg.norm(payload.velocity_ned_mps) * 100.0),
            vn=clamp_int16(velocity_north * 100.0),
            ve=clamp_int16(velocity_east * 100.0),
            vd=clamp_int16(velocity_down * 100.0),
            cog=0,
            satellites_visible=10,
        )

        quaternion = payload.attitude_quaternion_ned_frd_wxyz
        roll_speed, pitch_speed, yaw_speed = gyro
        self.connection.mav.hil_state_quaternion_send(
            time_usec=payload.time_usec,
            attitude_quaternion=[
                float(quaternion[0]),
                float(quaternion[1]),
                float(quaternion[2]),
                float(quaternion[3]),
            ],
            rollspeed=float(roll_speed),
            pitchspeed=float(pitch_speed),
            yawspeed=float(yaw_speed),
            lat=int(payload.latitude_deg * 1e7),
            lon=int(payload.longitude_deg * 1e7),
            alt=int(payload.altitude_msl_m * 1000.0),
            vx=clamp_int16(velocity_north * 100.0),
            vy=clamp_int16(velocity_east * 100.0),
            vz=clamp_int16(velocity_down * 100.0),
            ind_airspeed=clamp_uint16(
                np.linalg.norm(payload.velocity_ned_mps) * 100.0
            ),
            true_airspeed=clamp_uint16(
                np.linalg.norm(payload.velocity_ned_mps) * 100.0
            ),
            xacc=clamp_int16(acceleration[0] / 9.80665 * 1000.0),
            yacc=clamp_int16(acceleration[1] / 9.80665 * 1000.0),
            zacc=clamp_int16(acceleration[2] / 9.80665 * 1000.0),
        )

    def build_and_send_hil_sensor_payload(self) -> PX4HILSensorPayload:
        payload = build_px4_hil_sensor_payload(
            self.model,
            self.data,
            origin_latitude_deg=self.origin_latitude_deg,
            origin_longitude_deg=self.origin_longitude_deg,
            origin_altitude_m=self.origin_altitude_m,
        )
        self.send_hil_sensor_payload(payload)
        return payload

    def receive_hil_actuator_payload(
        self,
        timeout_seconds: float = 0.001,
        default_disarmed: bool = True,
    ) -> tuple[object | None, bool]:
        message = self.connection.recv_match(
            type="HIL_ACTUATOR_CONTROLS",
            blocking=False,
        )
        if message is None:
            return None, False if default_disarmed else True

        payload = parse_px4_hil_actuator_payload(
            time_usec=int(message.time_usec),
            controls=message.controls,
        )
        armed = bool(int(getattr(message, "mode", 0)) & MAV_MODE_FLAG_SAFETY_ARMED)
        return payload, armed

    def apply_latest_actuator_payload(
        self,
        timeout_seconds: float = 0.001,
    ) -> dict[str, float]:
        del timeout_seconds
        payload, armed = self.receive_hil_actuator_payload()
        if payload is None:
            apply_px4_hil_actuator_payload(
                self.model,
                self.data,
                parse_px4_hil_actuator_payload(
                    time_usec=int(self.data.time * 1e6),
                    controls=(0.0,) * 16,
                ),
                armed=False,
            )
            return {
                "thrust_fl": 0.0,
                "thrust_fr": 0.0,
                "thrust_rl": 0.0,
                "thrust_rr": 0.0,
            }

        return apply_px4_hil_actuator_payload(
            self.model,
            self.data,
            payload,
            armed=armed,
        )

    def step_once(self, real_time_sync: bool = True) -> dict[str, float]:
        loop_started = time.monotonic()
        mujoco.mj_forward(self.model, self.data)

        elapsed_since_sensor = float(self.data.time) - self.last_sensor_send_time
        if elapsed_since_sensor >= SENSOR_SEND_INTERVAL_SECONDS:
            self.build_and_send_hil_sensor_payload()
            self.last_sensor_send_time = float(self.data.time)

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
        while float(self.data.time) < final_time:
            applied = self.step_once(real_time_sync=real_time_sync)
            if int(round(self.data.time * 100.0)) % 100 == 0:
                print(
                    f"t={self.data.time:.2f}s "
                    f"fl={applied['thrust_fl']:.3f} "
                    f"fr={applied['thrust_fr']:.3f} "
                    f"rl={applied['thrust_rl']:.3f} "
                    f"rr={applied['thrust_rr']:.3f}"
                )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Bridge MuJoCo sensor state to PX4 SITL over MAVLink UDP.",
    )
    parser.add_argument(
        "--connection",
        default="tcpin:0.0.0.0:4560",
        help="PyMAVLink connection string (default: tcpin:0.0.0.0:4560)",
    )
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument(
        "--no-real-time",
        action="store_true",
        help="step as fast as possible instead of matching MuJoCo timestep",
    )
    parser.add_argument("--latitude", type=float, default=16.8661)
    parser.add_argument("--longitude", type=float, default=96.1951)
    parser.add_argument("--altitude", type=float, default=50.0)
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    transport = SITLTransport(
        model=model,
        data=data,
        connection_string=args.connection,
        origin_latitude_deg=args.latitude,
        origin_longitude_deg=args.longitude,
        origin_altitude_m=args.altitude,
    )
    try:
        transport.run(
            seconds=args.seconds,
            real_time_sync=not args.no_real_time,
        )
    finally:
        transport.close()


if __name__ == "__main__":
    main()
