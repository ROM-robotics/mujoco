"""Model-independent MuJoCo 4.1 / PX4 v1.17 fixed-multirotor adapter."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np

try:
    from .adapter_config import DroneAdapterConfig
    from .frame_conversion import ENU_TO_NED, altitude_to_pressure, local_ned_to_geodetic, rotation_matrix_to_quaternion, seconds_to_usec, quaternion_multiply
    from .mujoco_px4_conversion import PX4HILSensorPayload, PX4HILActuatorPayload
except ImportError:
    from adapter_config import DroneAdapterConfig
    from frame_conversion import ENU_TO_NED, altitude_to_pressure, local_ned_to_geodetic, rotation_matrix_to_quaternion, seconds_to_usec, quaternion_multiply
    from mujoco_px4_conversion import PX4HILSensorPayload, PX4HILActuatorPayload


class MuJoCoPX4Adapter:
    def __init__(self, model, data, config: DroneAdapterConfig | None = None):
        self.model, self.data = model, data
        self.config = config or DroneAdapterConfig()
        self.world_to_ned = {
            "ENU": ENU_TO_NED,
            "NWU": np.diag([1.0, -1.0, -1.0]),
            "NED": np.eye(3),
        }[self.config.world_frame]
        self.body_to_frd = np.diag([1.0, -1.0, -1.0]) if self.config.body_frame == "FLU" else np.eye(3)
        self.body_id = model.body(self.config.body_name).id
        joint_id = model.joint(self.config.free_joint_name).id
        if model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE or model.jnt_bodyid[joint_id] != self.body_id:
            raise ValueError("free_joint_name must be a free joint on body_name")
        if model.body_parentid[self.body_id] != 0:
            raise ValueError("selected drone must be a free root body directly under worldbody")
        self.qpos_address = int(model.jnt_qposadr[joint_id])
        self.dof_address = int(model.jnt_dofadr[joint_id])
        if any(model.body_rootid[bid] == self.body_id and bid != self.body_id and model.body_jntnum[bid] for bid in range(model.nbody)):
            raise ValueError("this fixed-geometry adapter requires a rigid vehicle; articulated payloads/tilt rotors require a custom adapter")
        if not np.allclose(self.world_to_ned @ model.opt.gravity, [0, 0, 9.81], atol=0.5):
            raise ValueError("gravity and configured world frame must give approximately +9.81 m/s² NED down")
        if not math.isfinite(model.opt.timestep) or model.opt.timestep <= 0:
            raise ValueError("physics timestep must be positive")
        self.actuator_ids = {r.actuator: model.actuator(r.actuator).id for r in self.config.rotors}
        self.imu_site_id = model.site(self.config.imu_site).id if self.config.imu_site else None
        if self.imu_site_id is not None:
            self._require_rigid_body(int(model.site_bodyid[self.imu_site_id]))
        self.sensor_addresses = None
        if self.config.accelerometer_sensor:
            addresses = []
            for name, kind in ((self.config.accelerometer_sensor, mujoco.mjtSensor.mjSENS_ACCELEROMETER), (self.config.gyroscope_sensor, mujoco.mjtSensor.mjSENS_GYRO)):
                sensor_id = model.sensor(name).id
                if model.sensor_type[sensor_id] != kind or model.sensor_objid[sensor_id] != self.imu_site_id:
                    raise ValueError(f"{name} must be the matching native IMU sensor on imu_site")
                addresses.append(int(model.sensor_adr[sensor_id]))
            self.sensor_addresses = tuple(addresses)
        self.visual_phase = dict.fromkeys(self.actuator_ids, 0.0)
        self.visual_base = {r.visual_geom: model.geom_quat[model.geom(r.visual_geom).id].copy() for r in self.config.rotors if r.visual_geom is not None}
        mujoco.mj_forward(model, data)
        self.range_address = None
        if self.config.rangefinder_sensor:
            sensor_id = model.sensor(self.config.rangefinder_sensor).id
            if model.sensor_type[sensor_id] != mujoco.mjtSensor.mjSENS_RANGEFINDER:
                raise ValueError("rangefinder_sensor must name a MuJoCo rangefinder")
            sid = int(model.sensor_objid[sensor_id])
            self._require_rigid_body(int(model.site_bodyid[sid]))
            direction = self.body_to_frd @ data.xmat[self.body_id].reshape(3, 3).T @ data.site_xmat[sid].reshape(3, 3)[:, 2]
            if not np.allclose(direction, [0, 0, 1], atol=1e-6):
                raise ValueError("rangefinder must face body FRD +Z (downwards)")
            self.range_address = int(model.sensor_adr[sensor_id])
        self.geometry = self._rotor_geometry()

    def _require_rigid_body(self, body_id):
        while body_id != self.body_id:
            if body_id == 0 or self.model.body_jntnum[body_id]:
                raise ValueError("rotor and IMU sites must be rigidly attached to the selected drone")
            body_id = int(self.model.body_parentid[body_id])

    def _rotor_geometry(self):
        model, data = self.model, self.data
        rotation = data.xmat[self.body_id].reshape(3, 3)
        center = data.subtree_com[self.body_id]
        geometry = []
        for rotor in self.config.rotors:
            aid = self.actuator_ids[rotor.actuator]
            if model.actuator_trntype[aid] != mujoco.mjtTrn.mjTRN_SITE:
                raise ValueError(f"{rotor.actuator}: only site-force rotor actuators are supported")
            if model.actuator_trnid[aid, 1] != -1:
                raise ValueError("reference-site transmissions require a custom adapter")
            sid = int(model.actuator_trnid[aid, 0])
            self._require_rigid_body(int(model.site_bodyid[sid]))
            if model.actuator_gaintype[aid] != mujoco.mjtGain.mjGAIN_FIXED or model.actuator_biastype[aid] != mujoco.mjtBias.mjBIAS_NONE:
                raise ValueError(f"{rotor.actuator}: rotor requires fixed gain and no force bias")
            low, high = model.actuator_ctrlrange[aid]
            if not model.actuator_ctrllimited[aid] or low != 0 or not np.isfinite(high) or high <= 0:
                raise ValueError(f"{rotor.actuator}: require a limited, nonnegative ctrlrange starting at zero")
            gain = float(model.actuator_gainprm[aid, 0])
            if not np.isfinite(gain) or gain <= 0:
                raise ValueError("rotor actuator gain must be positive")
            local_to_frd = self.body_to_frd @ rotation.T @ data.site_xmat[sid].reshape(3, 3)
            force = local_to_frd @ model.actuator_gear[aid, :3] * gain * high
            torque = local_to_frd @ model.actuator_gear[aid, 3:] * gain * high
            if not np.allclose(force[:2], 0, atol=1e-6) or force[2] >= 0:
                raise ValueError("standard multicopter allocator requires parallel, upwards rotor forces (FRD -Z)")
            if not np.allclose(torque[:2], 0, atol=1e-6):
                raise ValueError("rotor reaction moment must be parallel to its thrust axis")
            if rotor.visual_geom is not None:
                gid = model.geom(rotor.visual_geom).id
                if model.geom_contype[gid] or model.geom_conaffinity[gid]:
                    raise ValueError("animated visual rotor geoms must have collision disabled")
                self._require_rigid_body(int(model.geom_bodyid[gid]))
            position = self.body_to_frd @ rotation.T @ (data.site_xpos[sid] - center)
            geometry.append(dict(actuator=rotor.actuator, channel=rotor.channel, position_frd_m=position.tolist(), max_thrust_n=float(-force[2]), moment_ratio_m=float(torque[2] / -force[2])))
        # Validate controllability, including yaw; a yaw-free XML copy must not
        # silently be exported as a flight-capable vehicle.
        matrix = []
        for rotor in geometry:
            force = np.array([0, 0, -rotor["max_thrust_n"]])
            torque = np.cross(rotor["position_frd_m"], force)
            torque[2] += rotor["moment_ratio_m"] * rotor["max_thrust_n"]
            matrix.append([*torque, -force[2]])
        if np.linalg.matrix_rank(np.array(matrix).T) < 4:
            raise ValueError("rotor geometry cannot independently control roll, pitch, yaw and thrust")
        if sum(r["max_thrust_n"] for r in geometry) <= float(model.body_subtreemass[self.body_id]) * np.linalg.norm(model.opt.gravity):
            raise ValueError("maximum rotor thrust cannot support vehicle weight")
        return geometry

    def sensor_payload(self, latitude=16.8661, longitude=96.1951, altitude=50.0):
        model, data = self.model, self.data
        p, v = self.qpos_address, self.dof_address
        rotation = data.xmat[self.body_id].reshape(3, 3)
        ned_position = self.world_to_ned @ data.qpos[p:p + 3]
        ned_velocity = self.world_to_ned @ data.qvel[v:v + 3]
        attitude = self.world_to_ned @ rotation @ self.body_to_frd.T
        if self.sensor_addresses is not None:
            accel_adr, gyro_adr = self.sensor_addresses
            site_to_body = rotation.T @ data.site_xmat[self.imu_site_id].reshape(3, 3)
            specific_force = site_to_body @ data.sensordata[accel_adr:accel_adr + 3]
            omega = site_to_body @ data.sensordata[gyro_adr:gyro_adr + 3]
        else:
            omega = data.qvel[v + 3:v + 6]
            acceleration = data.qacc[v:v + 3].copy()
            if self.imu_site_id is not None:
                r = rotation.T @ (data.site_xpos[self.imu_site_id] - data.xpos[self.body_id])
                alpha = data.qacc[v + 3:v + 6]
                acceleration += rotation @ (np.cross(alpha, r) + np.cross(omega, np.cross(omega, r)))
            specific_force = rotation.T @ (acceleration - model.opt.gravity)
        lat, lon, alt = local_ned_to_geodetic(*ned_position, latitude, longitude, altitude)
        return PX4HILSensorPayload(
            time_usec=seconds_to_usec(float(data.time)),
            accelerometer_frd_mps2=self.body_to_frd @ specific_force,
            gyroscope_frd_radps=self.body_to_frd @ omega,
            magnetometer_frd_tesla=attitude.T @ np.asarray(self.config.magnetic_field_ned_tesla),
            barometer_altitude_m=alt, barometer_pressure_pa=altitude_to_pressure(alt),
            position_ned_m=ned_position.copy(), velocity_ned_mps=ned_velocity.copy(),
            attitude_quaternion_ned_frd_wxyz=rotation_matrix_to_quaternion(attitude),
            latitude_deg=lat, longitude_deg=lon, altitude_msl_m=alt,
        )

    def parse_controls(self, timestamp, controls, armed=True):
        values = list(controls)
        if not armed:
            return PX4HILActuatorPayload(int(timestamp), dict.fromkeys(self.actuator_ids, 0.0))
        if len(values) <= max(r.channel for r in self.config.rotors):
            raise ValueError("actuator packet is missing configured motor channels")
        outputs = {r.actuator: float(values[r.channel]) for r in self.config.rotors}
        if not all(np.isfinite(value) for value in outputs.values()):
            raise ValueError("configured rotor controls must be finite")
        return PX4HILActuatorPayload(int(timestamp), {name: float(np.clip(value, 0, 1)) for name, value in outputs.items()})

    def apply_controls(self, payload, armed):
        outputs = {}
        for name, aid in self.actuator_ids.items():
            output = 0.0 if not armed else payload.normalized_outputs[name] * self.model.actuator_ctrlrange[aid, 1]
            self.data.ctrl[aid] = output
            outputs[name] = float(output)
        return outputs

    def stop(self):
        return self.apply_controls(None, armed=False)

    def update_visuals(self, applied, armed):
        for rotor, geometry in zip(self.config.rotors, self.geometry):
            if rotor.visual_geom is None:
                continue
            aid = self.actuator_ids[rotor.actuator]
            normalized = float(np.clip(applied[rotor.actuator] / self.model.actuator_ctrlrange[aid, 1], 0, 1))
            # Geometry moment is FRD; the visual angle is in the model body axes.
            direction = -np.sign(geometry["moment_ratio_m"]) * self.body_to_frd[2, 2]
            self.visual_phase[rotor.actuator] += direction * 2 * math.pi * (2 + 8 * normalized) * self.model.opt.timestep * bool(armed)
            angle = self.visual_phase[rotor.actuator] % (2 * math.pi)
            gid = self.model.geom(rotor.visual_geom).id
            self.model.geom_sameframe[gid] = mujoco.mjtSameFrame.mjSAMEFRAME_NONE
            geom_body = int(self.model.geom_bodyid[gid])
            axis = self.data.xmat[geom_body].reshape(3, 3).T @ self.data.xmat[self.body_id].reshape(3, 3)[:, 2]
            spin = [math.cos(angle / 2), *(math.sin(angle / 2) * axis)]
            self.model.geom_quat[gid] = quaternion_multiply(spin, self.visual_base[rotor.visual_geom])

    def px4_parameters(self):
        parameters = dict(CA_AIRFRAME=0, CA_ROTOR_COUNT=len(self.geometry), SIM_GZ_EN=0, SENS_IMU_MODE=1, SENS_MAG_MODE=1, EKF2_MULTI_IMU=0, EKF2_MULTI_MAG=0)
        parameters["MAV_TYPE"] = {4: 2, 6: 13, 8: 14, 10: 35, 12: 29}.get(len(self.geometry), 2)
        weight = float(self.model.body_subtreemass[self.body_id]) * np.linalg.norm(self.model.opt.gravity)
        parameters["MPC_THR_HOVER"] = float(np.clip(weight / sum(r["max_thrust_n"] for r in self.geometry), 0.1, 0.9))
        for channel in range(16):
            parameters[f"PWM_MAIN_FUNC{channel + 1}"] = 0
        for index, rotor in enumerate(self.geometry):
            for axis, value in zip("XYZ", rotor["position_frd_m"]):
                parameters[f"CA_ROTOR{index}_P{axis}"] = value
            parameters[f"CA_ROTOR{index}_CT"] = rotor["max_thrust_n"] / max(r["max_thrust_n"] for r in self.geometry)
            parameters[f"CA_ROTOR{index}_KM"] = rotor["moment_ratio_m"]
            parameters[f"PWM_MAIN_FUNC{rotor['channel'] + 1}"] = 101 + index
        return parameters

    def description(self):
        return dict(mujoco_version=mujoco.__version__, body=self.config.body_name, free_joint=self.config.free_joint_name, world_frame=self.config.world_frame, body_frame=self.config.body_frame, mass_kg=float(self.model.body_subtreemass[self.body_id]), rotors=self.geometry, px4_parameters=self.px4_parameters())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--px4-params", type=Path, help="write numeric PX4_PARAM_* assignments for the launcher")
    args = parser.parse_args()
    config = DroneAdapterConfig.from_json(args.config) if args.config else DroneAdapterConfig()
    path = args.model or config.model_path
    if path is None:
        parser.error("supply --model or model_path in --config")
    model = mujoco.MjModel.from_xml_path(str(path))
    adapter = MuJoCoPX4Adapter(model, mujoco.MjData(model), config)
    if args.px4_params:
        args.px4_params.write_text("".join(f"PX4_PARAM_{key}={value:.12g}\n" for key, value in adapter.px4_parameters().items()))
    print(json.dumps(adapter.description(), indent=2))


if __name__ == "__main__":
    main()
