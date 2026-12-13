"""MuJoCo to PX4/SITL state and actuator conversion helpers."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Mapping

import mujoco
import numpy as np

try:
    from .frame_conversion import (
        enu_to_ned,
        local_ned_to_geodetic,
        MUJOCO_FLU_TO_PX4_FRD,
        normalized_to_range,
        pressure_to_altitude,
        quaternion_mujoco_flu_to_px4_frd,
        quaternion_to_rotation_matrix,
        range_to_normalized,
        seconds_to_usec,
    )
except ImportError:
    from frame_conversion import (
        enu_to_ned,
        local_ned_to_geodetic,
        MUJOCO_FLU_TO_PX4_FRD,
        normalized_to_range,
        pressure_to_altitude,
        quaternion_mujoco_flu_to_px4_frd,
        quaternion_to_rotation_matrix,
        range_to_normalized,
        seconds_to_usec,
    )


ROTOR_ACTUATOR_NAMES = (
    "thrust_fr",
    "thrust_rl",
    "thrust_fl",
    "thrust_rr",
)
DEFAULT_MAGNETIC_FIELD_NED_TESLA = (40.9e-6, 0.0, 17.2e-6)


@dataclass(frozen=True)
class DroneState:
    position_enu_m: np.ndarray
    position_ned_m: np.ndarray
    velocity_enu_mps: np.ndarray
    velocity_ned_mps: np.ndarray
    quaternion_wxyz: np.ndarray
    angular_velocity_radps: np.ndarray
    timestamp_usec: int


@dataclass(frozen=True)
class PX4IMUPayload:
    time_usec: int
    accelerometer_frd_mps2: np.ndarray
    gyroscope_frd_radps: np.ndarray


@dataclass(frozen=True)
class PX4GPSPayload:
    time_usec: int
    latitude_deg: float
    longitude_deg: float
    altitude_msl_m: float
    velocity_ned_mps: np.ndarray


@dataclass(frozen=True)
class PX4BarometerPayload:
    time_usec: int
    pressure_pa: float
    altitude_m: float


@dataclass(frozen=True)
class PX4MagnetometerPayload:
    time_usec: int
    magnetic_field_frd_tesla: np.ndarray


@dataclass(frozen=True)
class PX4HILSensorPayload:
    time_usec: int
    accelerometer_frd_mps2: np.ndarray
    gyroscope_frd_radps: np.ndarray
    magnetometer_frd_tesla: np.ndarray
    barometer_altitude_m: float
    barometer_pressure_pa: float
    position_ned_m: np.ndarray
    velocity_ned_mps: np.ndarray
    attitude_quaternion_ned_frd_wxyz: np.ndarray
    latitude_deg: float
    longitude_deg: float
    altitude_msl_m: float


@dataclass(frozen=True)
class PX4HILActuatorPayload:
    time_usec: int
    normalized_outputs: dict[str, float]


def _get_free_joint_addresses(model: mujoco.MjModel,
                               joint_name: str = "root_free") -> tuple[int, int]:
    joint_id = model.joint(joint_name).id
    qpos_address = int(model.jnt_qposadr[joint_id])
    dof_address = int(model.jnt_dofadr[joint_id])
    return qpos_address, dof_address


def read_world_position_enu(
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> np.ndarray:
    qpos_address, _ = _get_free_joint_addresses(model)
    return np.asarray(data.qpos[qpos_address:qpos_address + 3], dtype=np.float64)


def read_world_velocity_enu(
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> np.ndarray:
    _, dof_address = _get_free_joint_addresses(model)
    return np.asarray(data.qvel[dof_address:dof_address + 3], dtype=np.float64)


def read_world_quaternion_wxyz(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str = "capture_drone",
) -> np.ndarray:
    body_id = model.body(body_name).id
    quaternion = np.asarray(data.xquat[body_id], dtype=np.float64)
    if float(np.linalg.norm(quaternion)) == 0.0:
        qpos_address, _ = _get_free_joint_addresses(model)
        quaternion = np.asarray(
            data.qpos[qpos_address + 3:qpos_address + 7],
            dtype=np.float64,
        )
    return quaternion


def read_free_joint_angular_velocity(
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> np.ndarray:
    """Read free-joint angular velocity in the joint's local convention."""
    _, dof_address = _get_free_joint_addresses(model)
    return np.asarray(data.qvel[dof_address + 3:dof_address + 6], dtype=np.float64)


def read_drone_state(
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> DroneState:
    position_enu = read_world_position_enu(model, data)
    velocity_enu = read_world_velocity_enu(model, data)
    angular_velocity = read_free_joint_angular_velocity(model, data)
    return DroneState(
        position_enu_m=position_enu,
        position_ned_m=enu_to_ned(position_enu),
        velocity_enu_mps=velocity_enu,
        velocity_ned_mps=enu_to_ned(velocity_enu),
        quaternion_wxyz=read_world_quaternion_wxyz(model, data),
        angular_velocity_radps=angular_velocity,
        timestamp_usec=seconds_to_usec(float(data.time)),
    )


def get_actuator_addresses(
    model: mujoco.MjModel,
    actuator_names: Iterable[str] = ROTOR_ACTUATOR_NAMES,
) -> dict[str, int]:
    addresses: dict[str, int] = {}
    for name in actuator_names:
        actuator_id = model.actuator(name).id
        addresses[name] = int(actuator_id)
    return addresses


def apply_disarmed_state(
    data: mujoco.MjData,
    actuator_addresses: Mapping[str, int],
) -> None:
    for actuator_id in actuator_addresses.values():
        data.ctrl[int(actuator_id)] = 0.0


def apply_px4_normalized_actuator_outputs(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    normalized_outputs: Mapping[str, float],
    armed: bool,
    actuator_names: Iterable[str] = ROTOR_ACTUATOR_NAMES,
) -> dict[str, float]:
    """Map PX4 normalized rotor outputs to existing MuJoCo actuator ranges."""
    addresses = get_actuator_addresses(model, actuator_names)
    if not armed:
        apply_disarmed_state(data, addresses)
        return {name: 0.0 for name in addresses}

    applied: dict[str, float] = {}
    for name in addresses:
        if name not in normalized_outputs:
            raise KeyError(f"missing PX4 actuator output for {name}")
        actuator_id = addresses[name]
        lower, upper = model.actuator_ctrlrange[actuator_id]
        thrust = normalized_to_range(normalized_outputs[name], lower, upper)
        data.ctrl[actuator_id] = thrust
        applied[name] = float(thrust)
    return applied


def read_px4_imu_payload(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str = "capture_drone",
) -> PX4IMUPayload:
    """Build a PX4-FRD IMU payload from MuJoCo free-joint and body data."""
    _, dof_address = _get_free_joint_addresses(model)

    mujoco_linear_acceleration_world = np.asarray(
        data.qacc[dof_address:dof_address + 3],
        dtype=np.float64,
    )
    gravity_world = np.asarray(model.opt.gravity, dtype=np.float64)
    specific_force_world = mujoco_linear_acceleration_world - gravity_world

    body_id = model.body(body_name).id
    rotation_world_to_mujoco_body = np.asarray(
        data.xmat[body_id].reshape(3, 3),
        dtype=np.float64,
    ).T
    specific_force_flu = rotation_world_to_mujoco_body @ specific_force_world
    accelerometer_frd = MUJOCO_FLU_TO_PX4_FRD @ specific_force_flu

    gyro_flu = read_free_joint_angular_velocity(model, data)
    gyroscope_frd = MUJOCO_FLU_TO_PX4_FRD @ gyro_flu

    return PX4IMUPayload(
        time_usec=seconds_to_usec(float(data.time)),
        accelerometer_frd_mps2=accelerometer_frd,
        gyroscope_frd_radps=gyroscope_frd,
    )


def read_px4_gps_payload(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    origin_latitude_deg: float,
    origin_longitude_deg: float,
    origin_altitude_m: float,
) -> PX4GPSPayload:
    """Build a geodetic GPS payload from local MuJoCo/NED position."""
    state = read_drone_state(model, data)
    north_m, east_m, down_m = state.position_ned_m
    latitude_deg, longitude_deg, altitude_msl_m = local_ned_to_geodetic(
        north_m,
        east_m,
        down_m,
        origin_latitude_deg,
        origin_longitude_deg,
        origin_altitude_m,
    )
    return PX4GPSPayload(
        time_usec=state.timestamp_usec,
        latitude_deg=latitude_deg,
        longitude_deg=longitude_deg,
        altitude_msl_m=altitude_msl_m,
        velocity_ned_mps=state.velocity_ned_mps,
    )


def read_px4_barometer_payload(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    sea_level_pressure_pa: float = 101325.0,
    origin_altitude_m: float = 0.0,
) -> PX4BarometerPayload:
    """Build pressure and MSL altitude using the same origin as GPS."""
    state = read_drone_state(model, data)
    altitude_m = origin_altitude_m - float(state.position_ned_m[2])
    pressure_pa = (
        sea_level_pressure_pa
        * (1.0 - altitude_m / 44330.0) ** 5.255
    )
    return PX4BarometerPayload(
        time_usec=state.timestamp_usec,
        pressure_pa=float(pressure_pa),
        altitude_m=altitude_m,
    )


def read_px4_magnetometer_payload(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    magnetic_field_ned_tesla: Iterable[float] = DEFAULT_MAGNETIC_FIELD_NED_TESLA,
) -> PX4MagnetometerPayload:
    """Rotate a configurable Earth magnetic field into PX4-FRD body axes."""
    quaternion = read_world_quaternion_wxyz(model, data)
    px4_quaternion = quaternion_mujoco_flu_to_px4_frd(quaternion)
    world_to_body_ned_frd = quaternion_to_rotation_matrix(px4_quaternion).T
    magnetic_field = np.asarray(magnetic_field_ned_tesla, dtype=np.float64)
    if magnetic_field.shape != (3,):
        raise ValueError("magnetic_field_ned_tesla must contain 3 values")
    magnetic_field_frd = world_to_body_ned_frd @ magnetic_field
    return PX4MagnetometerPayload(
        time_usec=seconds_to_usec(float(data.time)),
        magnetic_field_frd_tesla=magnetic_field_frd,
    )


def build_px4_hil_sensor_payload(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    origin_latitude_deg: float = 0.0,
    origin_longitude_deg: float = 0.0,
    origin_altitude_m: float = 0.0,
    sea_level_pressure_pa: float = 101325.0,
    magnetic_field_ned_tesla: Iterable[float] = DEFAULT_MAGNETIC_FIELD_NED_TESLA,
) -> PX4HILSensorPayload:
    """Build all transport-neutral HIL sensor fields from MuJoCo state."""
    state = read_drone_state(model, data)
    imu = read_px4_imu_payload(model, data)
    barometer = read_px4_barometer_payload(
        model,
        data,
        sea_level_pressure_pa=sea_level_pressure_pa,
        origin_altitude_m=origin_altitude_m,
    )
    magnetometer = read_px4_magnetometer_payload(
        model,
        data,
        magnetic_field_ned_tesla=magnetic_field_ned_tesla,
    )
    gps = read_px4_gps_payload(
        model,
        data,
        origin_latitude_deg=origin_latitude_deg,
        origin_longitude_deg=origin_longitude_deg,
        origin_altitude_m=origin_altitude_m,
    )
    px4_quaternion = quaternion_mujoco_flu_to_px4_frd(
        state.quaternion_wxyz
    )
    return PX4HILSensorPayload(
        time_usec=state.timestamp_usec,
        accelerometer_frd_mps2=imu.accelerometer_frd_mps2,
        gyroscope_frd_radps=imu.gyroscope_frd_radps,
        magnetometer_frd_tesla=magnetometer.magnetic_field_frd_tesla,
        barometer_altitude_m=barometer.altitude_m,
        barometer_pressure_pa=barometer.pressure_pa,
        position_ned_m=state.position_ned_m,
        velocity_ned_mps=state.velocity_ned_mps,
        attitude_quaternion_ned_frd_wxyz=px4_quaternion,
        latitude_deg=gps.latitude_deg,
        longitude_deg=gps.longitude_deg,
        altitude_msl_m=gps.altitude_msl_m,
    )


def parse_px4_hil_actuator_payload(
    time_usec: int,
    controls: Iterable[float],
    actuator_names: Iterable[str] = ROTOR_ACTUATOR_NAMES,
) -> PX4HILActuatorPayload:
    """Parse raw HIL actuator controls into named [0, 1] rotor outputs."""
    control_values = list(controls)
    names = list(actuator_names)
    if len(control_values) < len(names):
        raise ValueError("HIL actuator controls do not contain all rotor outputs")
    if not np.all(np.isfinite(control_values[:len(names)])):
        raise ValueError("HIL actuator controls must be finite")
    normalized_outputs = {
        name: min(1.0, max(0.0, float(control_values[index])))
        for index, name in enumerate(names)
    }
    return PX4HILActuatorPayload(
        time_usec=int(time_usec),
        normalized_outputs=normalized_outputs,
    )


def apply_px4_hil_actuator_payload(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    payload: PX4HILActuatorPayload,
    armed: bool,
) -> dict[str, float]:
    """Apply a parsed PX4 HIL actuator payload to MuJoCo."""
    return apply_px4_normalized_actuator_outputs(
        model=model,
        data=data,
        normalized_outputs=payload.normalized_outputs,
        armed=armed,
    )
