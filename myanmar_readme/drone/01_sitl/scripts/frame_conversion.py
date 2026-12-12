"""Pure coordinate, unit, quaternion, and timestamp conversions.

This module intentionally has no MuJoCo or MAVLink dependencies.
All public vector helpers accept one-dimensional array-like objects and
return NumPy arrays.
"""

from __future__ import annotations

import math
from typing import Iterable

import numpy as np


ENU_TO_NED = np.array(
    [
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ],
    dtype=np.float64,
)
NED_TO_ENU = ENU_TO_NED.copy()


def _vector3(values: Iterable[float], name: str = "vector") -> np.ndarray:
    vector = np.asarray(values, dtype=np.float64)
    if vector.shape != (3,):
        raise ValueError(f"{name} must contain exactly 3 values")
    return vector


def enu_to_ned(position_enu_m: Iterable[float]) -> np.ndarray:
    """Convert an ENU vector to NED."""
    return ENU_TO_NED @ _vector3(position_enu_m, "position_enu_m")


def ned_to_enu(position_ned_m: Iterable[float]) -> np.ndarray:
    """Convert an NED vector to ENU."""
    return NED_TO_ENU @ _vector3(position_ned_m, "position_ned_m")


def normalize_quaternion(quaternion_wxyz: Iterable[float]) -> np.ndarray:
    """Normalize a (w, x, y, z) quaternion."""
    quaternion = _vector4(quaternion_wxyz)
    norm = float(np.linalg.norm(quaternion))
    if norm == 0.0:
        raise ValueError("quaternion norm must be non-zero")
    return quaternion / norm


def _vector4(values: Iterable[float]) -> np.ndarray:
    vector = np.asarray(values, dtype=np.float64)
    if vector.shape != (4,):
        raise ValueError("quaternion must contain exactly 4 values")
    return vector


def quaternion_multiply(first_wxyz: Iterable[float],
                        second_wxyz: Iterable[float]) -> np.ndarray:
    """Multiply two quaternions using Hamilton (w, x, y, z) convention."""
    first = normalize_quaternion(first_wxyz)
    second = normalize_quaternion(second_wxyz)
    w1, x1, y1, z1 = first
    w2, x2, y2, z2 = second
    return normalize_quaternion(
        (
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        )
    )


def quaternion_to_rotation_matrix(quaternion_wxyz: Iterable[float]) -> np.ndarray:
    """Convert a normalized (w, x, y, z) quaternion to a 3x3 matrix."""
    w, x, y, z = normalize_quaternion(quaternion_wxyz)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rotation_matrix_to_quaternion(rotation: Iterable[Iterable[float]]) -> np.ndarray:
    """Convert a 3x3 rotation matrix to a (w, x, y, z) quaternion."""
    matrix = np.asarray(rotation, dtype=np.float64)
    if matrix.shape != (3, 3):
        raise ValueError("rotation must be a 3x3 matrix")

    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quaternion = (
            0.25 * scale,
            (matrix[2, 1] - matrix[1, 2]) / scale,
            (matrix[0, 2] - matrix[2, 0]) / scale,
            (matrix[1, 0] - matrix[0, 1]) / scale,
        )
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        quaternion = (
            (matrix[2, 1] - matrix[1, 2]) / scale,
            0.25 * scale,
            (matrix[0, 1] + matrix[1, 0]) / scale,
            (matrix[0, 2] + matrix[2, 0]) / scale,
        )
    elif matrix[1, 1] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        quaternion = (
            (matrix[0, 2] - matrix[2, 0]) / scale,
            (matrix[0, 1] + matrix[1, 0]) / scale,
            0.25 * scale,
            (matrix[1, 2] + matrix[2, 1]) / scale,
        )
    else:
        scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        quaternion = (
            (matrix[1, 0] - matrix[0, 1]) / scale,
            (matrix[0, 2] + matrix[2, 0]) / scale,
            (matrix[1, 2] + matrix[2, 1]) / scale,
            0.25 * scale,
        )
    return normalize_quaternion(quaternion)


def seconds_to_usec(seconds: float) -> int:
    """Convert elapsed seconds to MAVLink microseconds."""
    if seconds < 0.0:
        raise ValueError("elapsed seconds must be non-negative")
    return int(round(seconds * 1_000_000))


def usec_to_seconds(time_usec: int) -> float:
    """Convert MAVLink microseconds to elapsed seconds."""
    if time_usec < 0:
        raise ValueError("microseconds must be non-negative")
    return time_usec / 1_000_000


def degrees_to_radians(degrees: float) -> float:
    return degrees * math.pi / 180.0


def radians_to_degrees(radians: float) -> float:
    return radians * 180.0 / math.pi


def rpm_to_rad_per_sec(rpm: float) -> float:
    return rpm * 2.0 * math.pi / 60.0


def rad_per_sec_to_rpm(rad_per_sec: float) -> float:
    return rad_per_sec * 60.0 / (2.0 * math.pi)


def pressure_to_altitude(
    pressure_pa: float,
    sea_level_pressure_pa: float = 101325.0,
) -> float:
    """Estimate altitude in metres using the standard barometric formula."""
    if pressure_pa <= 0.0 or sea_level_pressure_pa <= 0.0:
        raise ValueError("pressure values must be positive")
    ratio = pressure_pa / sea_level_pressure_pa
    return 44330.0 * (1.0 - ratio ** 0.1903)


def altitude_to_pressure(
    altitude_m: float,
    sea_level_pressure_pa: float = 101325.0,
) -> float:
    """Estimate pressure in pascals for a given altitude in metres."""
    if sea_level_pressure_pa <= 0.0:
        raise ValueError("sea-level pressure must be positive")
    return sea_level_pressure_pa * (1.0 - altitude_m / 44330.0) ** 5.255


def normalized_to_range(
    normalized: float,
    lower: float,
    upper: float,
) -> float:
    """Clamp a [0, 1] normalized value and linearly map it to a range."""
    value = min(1.0, max(0.0, float(normalized)))
    return lower + value * (upper - lower)


def range_to_normalized(
    value: float,
    lower: float,
    upper: float,
) -> float:
    """Clamp a value to [lower, upper] and map it linearly to [0, 1]."""
    if upper <= lower:
        raise ValueError("upper must be greater than lower")
    clamped = min(upper, max(lower, float(value)))
    return (clamped - lower) / (upper - lower)


MUJOCO_FLU_TO_PX4_FRD = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
    ],
    dtype=np.float64,
)


def quaternion_mujoco_flu_to_px4_frd(
    quaternion_mujoco_wxyz: Iterable[float],
) -> np.ndarray:
    """Convert an ENU/FLU-body MuJoCo attitude to a NED/FRD attitude.

    This helper assumes the MuJoCo body's forward-left-up axes correspond
    to the common FLU convention. The world ENU-to-NED rotation and body
    FLU-to-FRD rotation are both applied explicitly.
    """
    rotation_mujoco_world = quaternion_to_rotation_matrix(quaternion_mujoco_wxyz)
    rotation_px4_world = ENU_TO_NED @ rotation_mujoco_world @ MUJOCO_FLU_TO_PX4_FRD
    return rotation_matrix_to_quaternion(rotation_px4_world)


def geodetic_to_local_ned(
    latitude_deg: float,
    longitude_deg: float,
    altitude_m: float,
    origin_latitude_deg: float,
    origin_longitude_deg: float,
    origin_altitude_m: float,
) -> np.ndarray:
    """Convert WGS84 coordinates to local NED using a small-region approximation."""
    earth_radius_m = 6378137.0
    latitude_rad = math.radians(origin_latitude_deg)
    north_m = math.radians(latitude_deg - origin_latitude_deg) * earth_radius_m
    east_m = (
        math.radians(longitude_deg - origin_longitude_deg)
        * earth_radius_m
        * math.cos(latitude_rad)
    )
    down_m = origin_altitude_m - altitude_m
    return np.array([north_m, east_m, down_m], dtype=np.float64)


def local_ned_to_geodetic(
    north_m: float,
    east_m: float,
    down_m: float,
    origin_latitude_deg: float,
    origin_longitude_deg: float,
    origin_altitude_m: float,
) -> tuple[float, float, float]:
    """Convert local NED coordinates to WGS84 for a small region."""
    earth_radius_m = 6378137.0
    latitude_rad = math.radians(origin_latitude_deg)
    latitude_deg = origin_latitude_deg + math.degrees(north_m / earth_radius_m)
    longitude_deg = origin_longitude_deg + math.degrees(
        east_m / (earth_radius_m * math.cos(latitude_rad))
    )
    altitude_m = origin_altitude_m - down_m
    return latitude_deg, longitude_deg, altitude_m
