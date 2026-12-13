"""Portable model contract. No MuJoCo, PX4 or MAVLink imports are required."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class RotorConfig:
    actuator: str
    channel: int
    visual_geom: str | None = None

    def __post_init__(self):
        if not isinstance(self.actuator, str) or not self.actuator:
            raise ValueError("rotor actuator must be a nonempty name")
        if type(self.channel) is not int or not 0 <= self.channel < 16:
            raise ValueError("MAVLink actuator channel must be an integer in [0, 15]")
        if self.visual_geom is not None and (not isinstance(self.visual_geom, str) or not self.visual_geom):
            raise ValueError("visual_geom must be a nonempty name or null")


DEFAULT_ROTORS = (
    RotorConfig("thrust_fr", 0, "disc_fr"),
    RotorConfig("thrust_rl", 1, "disc_rl"),
    RotorConfig("thrust_fl", 2, "disc_fl"),
    RotorConfig("thrust_rr", 3, "disc_rr"),
)


@dataclass(frozen=True)
class DroneAdapterConfig:
    body_name: str = "capture_drone"
    free_joint_name: str = "root_free"
    world_frame: str = "ENU"
    body_frame: str = "FLU"
    rotors: tuple[RotorConfig, ...] = DEFAULT_ROTORS
    imu_site: str | None = None
    accelerometer_sensor: str | None = None
    gyroscope_sensor: str | None = None
    model_path: str | None = None
    rangefinder_sensor: str | None = None
    range_min_m: float = 0.05
    range_max_m: float = 10.0
    publish_vision_odometry: bool = False
    magnetic_field_ned_tesla: tuple[float, float, float] = (40.9e-6, 0.0, 17.2e-6)

    def __post_init__(self):
        if self.world_frame not in ("ENU", "NWU", "NED"):
            raise ValueError("world_frame must be ENU, NWU or NED")
        if self.body_frame not in ("FLU", "FRD"):
            raise ValueError("body_frame must be FLU or FRD")
        if not 4 <= len(self.rotors) <= 12:
            raise ValueError("PX4 v1.17 fixed multirotors require 4–12 configured rotors")
        if len({r.actuator for r in self.rotors}) != len(self.rotors):
            raise ValueError("rotor actuator names must be unique")
        if len({r.channel for r in self.rotors}) != len(self.rotors):
            raise ValueError("rotor MAVLink channels must be unique")
        if bool(self.accelerometer_sensor) != bool(self.gyroscope_sensor):
            raise ValueError("configure both accelerometer_sensor and gyroscope_sensor")
        if self.accelerometer_sensor and not self.imu_site:
            raise ValueError("native IMU sensors require imu_site for their orientation")
        if not all(isinstance(name, str) and name for name in (self.body_name, self.free_joint_name)):
            raise ValueError("body and free joint names cannot be empty")
        for name in (self.imu_site, self.accelerometer_sensor, self.gyroscope_sensor, self.rangefinder_sensor):
            if name is not None and (not isinstance(name, str) or not name):
                raise ValueError("optional sensor/site names must be nonempty strings or null")
        if not all(math.isfinite(v) for v in (self.range_min_m, self.range_max_m)) or not 0 <= self.range_min_m < self.range_max_m <= 655.34:
            raise ValueError("range bounds must satisfy 0 <= min < max <= 655.34 metres")
        if type(self.publish_vision_odometry) is not bool:
            raise ValueError("publish_vision_odometry must be true or false")
        if len(self.magnetic_field_ned_tesla) != 3 or not all(math.isfinite(v) for v in self.magnetic_field_ned_tesla) or sum(v * v for v in self.magnetic_field_ned_tesla) == 0:
            raise ValueError("magnetic_field_ned_tesla must contain three finite values and have nonzero magnitude")
        visuals = [r.visual_geom for r in self.rotors if r.visual_geom is not None]
        if len(visuals) != len(set(visuals)):
            raise ValueError("visual rotor geoms must be unique")

    @property
    def actuator_names(self) -> tuple[str, ...]:
        return tuple(r.actuator for r in self.rotors)

    @classmethod
    def from_json(cls, path: str | Path) -> "DroneAdapterConfig":
        path = Path(path).resolve()
        values = json.loads(path.read_text())
        if not isinstance(values, dict):
            raise ValueError("adapter configuration must be a JSON object")
        values = dict(values)
        if values.get("model_path"):
            values["model_path"] = str((path.parent / values["model_path"]).resolve())
        try:
            if "rotors" in values:
                values["rotors"] = tuple(RotorConfig(**r) for r in values["rotors"])
            return cls(**values)
        except TypeError as exc:
            raise ValueError(f"unknown or invalid adapter configuration: {exc}") from exc
