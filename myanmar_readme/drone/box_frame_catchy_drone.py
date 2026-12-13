import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer


MODEL_PATH = Path(__file__).with_name("box_frame_catchy_drone.xml")
SITL_SCRIPTS_PATH = Path(__file__).resolve().parent / "01_sitl" / "scripts"

if str(SITL_SCRIPTS_PATH) not in sys.path:
    sys.path.insert(0, str(SITL_SCRIPTS_PATH))

TARGET_POSITION = (0.0, 0.0, 1.8)
POSITION_GAINS = (1.8, 1.8, 1.2)
VELOCITY_GAINS = (1.8, 1.8, 6.5)
ATTITUDE_GAINS = (16.0, 16.0)
ANGULAR_VELOCITY_GAINS = (3.0, 3.0)
ROTOR_SPIN_DIRECTIONS = {
    "thrust_fl": 1.0,
    "thrust_fr": -1.0,
    "thrust_rl": -1.0,
    "thrust_rr": 1.0,
}
# Slow visual speeds keep two-blade propellers readable in the 60 Hz viewer.
# These are animation rates, not simulated motor RPM.
ROTOR_VISUAL_IDLE_HZ = 2.0
ROTOR_VISUAL_MAX_HZ = 10.0


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


def quaternion_euler(model: mujoco.MjModel, data: mujoco.MjData, body_id: int) -> tuple[float, float, float]:
    rotation = data.xmat[body_id].reshape(3, 3)
    roll = math.atan2(rotation[2, 1], rotation[2, 2])
    pitch = math.asin(clamp(-rotation[2, 0], -1.0, 1.0))
    yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return roll, pitch, yaw


def calculate_controls(
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> dict[str, float]:
    body_id = model.body("capture_drone").id
    joint_id = model.joint("root_free").id
    qpos_address = int(model.jnt_qposadr[joint_id])
    dof_address = int(model.jnt_dofadr[joint_id])
    position = data.qpos[qpos_address:qpos_address + 3]
    linear_velocity = data.qvel[dof_address:dof_address + 3]
    angular_velocity = data.qvel[dof_address + 3:dof_address + 6]
    roll, pitch, _ = quaternion_euler(model, data, body_id)

    position_error = [
        TARGET_POSITION[index] - float(position[index])
        for index in range(3)
    ]
    desired_acceleration = [
        POSITION_GAINS[index] * position_error[index]
        - VELOCITY_GAINS[index] * float(linear_velocity[index])
        for index in range(3)
    ]

    gravity = abs(float(model.opt.gravity[2]))
    mass = float(model.body_subtreemass[body_id])
    desired_vertical_acceleration = gravity + desired_acceleration[2]
    force_x = clamp(mass * desired_acceleration[0], -20.0, 20.0)
    force_y = clamp(mass * desired_acceleration[1], -20.0, 20.0)
    force_z = clamp(mass * desired_vertical_acceleration, 0.0, 60.0)

    torque_x = (
        ATTITUDE_GAINS[0] * (0.0 - roll)
        - ANGULAR_VELOCITY_GAINS[0] * float(angular_velocity[0])
    )
    torque_y = (
        ATTITUDE_GAINS[1] * (0.0 - pitch)
        - ANGULAR_VELOCITY_GAINS[1] * float(angular_velocity[1])
    )
    torque_z = -3.0 * float(angular_velocity[2])

    torque_x = clamp(torque_x, -5.0, 5.0)
    torque_y = clamp(torque_y, -5.0, 5.0)
    torque_z = clamp(torque_z, -2.0, 2.0)

    data.xfrc_applied[body_id, :] = (
        force_x,
        force_y,
        force_z,
        torque_x,
        torque_y,
        torque_z,
    )

    report = {
        "x": float(position[0]),
        "y": float(position[1]),
        "z": float(position[2]),
        "roll": math.degrees(roll),
        "pitch": math.degrees(pitch),
        "thrust": math.sqrt(
            force_x * force_x + force_y * force_y + force_z * force_z
        ),
    }
    return report


def run_headless(model: mujoco.MjModel, data: mujoco.MjData, steps: int) -> None:
    report = {}

    for step in range(steps):
        mujoco.mj_forward(model, data)
        report = calculate_controls(model, data)
        mujoco.mj_step(model, data)

        if step % 500 == 0:
            print(
                f"t={data.time:.2f}s "
                f"x={report['x']:.3f}m y={report['y']:.3f}m "
                f"z={report['z']:.3f}m "
                f"roll={report['roll']:.1f}deg pitch={report['pitch']:.1f}deg"
            )

    print(
        f"Final t={data.time:.2f}s "
        f"x={report['x']:.3f}m y={report['y']:.3f}m "
        f"z={report['z']:.3f}m "
        f"roll={report['roll']:.1f}deg pitch={report['pitch']:.1f}deg "
        f"thrust={report['thrust']:.2f}N"
    )


def run_viewer(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    next_report_time = 1.0
    rotor_phase = dict.fromkeys(ROTOR_SPIN_DIRECTIONS, 0.0)

    with mujoco.viewer.launch_passive(model, data, show_right_ui=False) as viewer:
        while viewer.is_running():
            loop_started = time.monotonic()

            with viewer.lock():
                mujoco.mj_forward(model, data)
                report = calculate_controls(model, data)
                mujoco.mj_step(model, data)
                update_rotor_visuals(
                    model,
                    dict.fromkeys(ROTOR_SPIN_DIRECTIONS, report["thrust"] / 4.0),
                    rotor_phase,
                )
                mujoco.mj_forward(model, data)
            viewer.sync()

            if data.time >= next_report_time:
                print(
                    f"t={data.time:.1f}s "
                    f"x={report['x']:.3f}m y={report['y']:.3f}m "
                    f"z={report['z']:.3f}m "
                    f"roll={report['roll']:.1f}deg pitch={report['pitch']:.1f}deg "
                    f"thrust={report['thrust']:.2f}N"
                )
                next_report_time += 1.0

            remaining = model.opt.timestep - (time.monotonic() - loop_started)
            if remaining > 0:
                time.sleep(remaining)


def run_sitl_headless(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    seconds: float,
    connection: str,
    latitude: float,
    longitude: float,
    altitude: float,
    real_time_sync: bool,
) -> None:
    from sitl_transport import SITLTransport

    transport = SITLTransport(
        model=model,
        data=data,
        connection_string=connection,
        origin_latitude_deg=latitude,
        origin_longitude_deg=longitude,
        origin_altitude_m=altitude,
    )
    try:
        transport.run(
            seconds=seconds,
            real_time_sync=real_time_sync,
        )
    finally:
        transport.close()


def run_sitl_viewer(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    connection: str,
    latitude: float,
    longitude: float,
    altitude: float,
    real_time_sync: bool,
) -> None:
    from sitl_transport import SITLTransport

    transport = SITLTransport(
        model=model,
        data=data,
        connection_string=connection,
        origin_latitude_deg=latitude,
        origin_longitude_deg=longitude,
        origin_altitude_m=altitude,
    )
    try:
        rotor_phase = dict.fromkeys(ROTOR_SPIN_DIRECTIONS, 0.0)
        with mujoco.viewer.launch_passive(
            model,
            data,
            show_right_ui=False,
        ) as viewer:
            next_report_time = 1.0
            next_render_time = time.monotonic()
            while viewer.is_running():
                with viewer.lock():
                    applied = transport.step_once(real_time_sync=real_time_sync)
                    update_rotor_visuals(
                        model, applied, rotor_phase,
                        armed=transport.last_actuator_armed and not transport.actuator_timed_out,
                    )
                    mujoco.mj_forward(model, data)
                now = time.monotonic()
                if now >= next_render_time:
                    viewer.sync()
                    next_render_time = now + 1.0 / 60.0

                if data.time >= next_report_time:
                    print(
                        f"t={data.time:.1f}s "
                        f"fl={applied['thrust_fl']:.3f} "
                        f"fr={applied['thrust_fr']:.3f} "
                        f"rl={applied['thrust_rl']:.3f} "
                        f"rr={applied['thrust_rr']:.3f}"
                    )
                    next_report_time += 1.0
    finally:
        transport.close()


def update_rotor_visuals(
    model: mujoco.MjModel,
    applied: dict[str, float],
    rotor_phase: dict[str, float],
    armed: bool | None = None,
) -> None:
    """Animate propellers without changing physical actuator outputs.

    SITL passes the current arm state, including armed idle at zero thrust.
    Standalone callers can omit it to animate only rotors producing thrust.
    """
    for name, direction in ROTOR_SPIN_DIRECTIONS.items():
        actuator_id = model.actuator(name).id
        max_thrust = float(model.actuator_ctrlrange[actuator_id, 1])
        output = clamp(applied[name] / max_thrust, 0.0, 1.0) if max_thrust > 0 else 0.0
        running = armed if armed is not None else output > 0.0
        spin_hz = (
            ROTOR_VISUAL_IDLE_HZ + (ROTOR_VISUAL_MAX_HZ - ROTOR_VISUAL_IDLE_HZ) * output
            if running else 0.0
        )
        rotor_phase[name] = (
            rotor_phase[name]
            + direction * 2.0 * math.pi * spin_hz
            * float(model.opt.timestep)
        ) % (2.0 * math.pi)
        geom_id = model.geom(name.replace("thrust_", "disc_")).id
        # XML compilation marked these initially aligned geoms BODYROT. MuJoCo
        # otherwise skips geom_quat when computing the rendered world rotation.
        model.geom_sameframe[geom_id] = mujoco.mjtSameFrame.mjSAMEFRAME_NONE
        half_angle = rotor_phase[name] * 0.5
        model.geom_quat[geom_id] = (
            math.cos(half_angle),
            0.0,
            0.0,
            math.sin(half_angle),
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Simulate and control the box-frame drone in MuJoCo."
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="run without an interactive viewer",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=20.0,
        help="headless simulation duration (default: 20 seconds)",
    )
    parser.add_argument(
        "--sitl",
        action="store_true",
        help="use PX4 SITL actuator commands instead of the built-in controller",
    )
    parser.add_argument(
        "--px4-address",
        default="tcpin:0.0.0.0:4560",
        help="PyMAVLink SITL connection string (default: tcpin:0.0.0.0:4560)",
    )
    parser.add_argument(
        "--latitude",
        type=float,
        default=16.8661,
        help="SITL GPS origin latitude (default: 16.8661)",
    )
    parser.add_argument(
        "--longitude",
        type=float,
        default=96.1951,
        help="SITL GPS origin longitude (default: 96.1951)",
    )
    parser.add_argument(
        "--altitude",
        type=float,
        default=50.0,
        help="SITL GPS origin altitude in metres (default: 50)",
    )
    parser.add_argument(
        "--no-real-time",
        action="store_true",
        help="in SITL mode, run as fast as possible",
    )
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    if args.sitl:
        if args.headless:
            run_sitl_headless(
                model=model,
                data=data,
                seconds=args.seconds,
                connection=args.px4_address,
                latitude=args.latitude,
                longitude=args.longitude,
                altitude=args.altitude,
                real_time_sync=not args.no_real_time,
            )
        else:
            run_sitl_viewer(
                model=model,
                data=data,
                connection=args.px4_address,
                latitude=args.latitude,
                longitude=args.longitude,
                altitude=args.altitude,
                real_time_sync=not args.no_real_time,
            )
        return

    if args.headless:
        steps = max(1, round(args.seconds / model.opt.timestep))
        run_headless(model, data, steps)
    else:
        run_viewer(model, data)


if __name__ == "__main__":
    main()
