import math
import time
from pathlib import Path
import tkinter as tk

import mujoco
import mujoco.viewer


MODEL_PATH = Path(__file__).with_name("six_dof_arm.xml")
JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 7))
ACTUATOR_NAMES = tuple(f"motor{i}" for i in range(1, 7))
TARGET_POSITIONS = (0.35, -0.45, 0.35, 0.2, -0.25, 0.15)
PID_GAINS = (
    (70.0, 2.0, 14.0),
    (80.0, 3.0, 16.0),
    (50.0, 2.0, 10.0),
    (10.0, 0.3, 2.5),
    (8.0, 0.3, 2.2),
    (6.0, 0.2, 1.8),
)
INTEGRAL_LIMITS = (1.0, 1.0, 1.0, 0.5, 0.5, 0.5)
RAMP_SECONDS = 0.8
GRIPPER_ACTUATOR_NAME = "gripper_motor"
GRIPPER_CLOSED_WIDTH_MM = 20.0
GRIPPER_OPEN_WIDTH_MM = 90.0


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


class PIDController:
    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        integral_limit: float,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.integral = 0.0

    def update(
        self,
        error: float,
        velocity: float,
        bias_torque: float,
        timestep: float,
        effort_limit: float,
    ) -> float:
        previous_integral = self.integral
        candidate_integral = clamp(
            previous_integral + error * timestep,
            -self.integral_limit,
            self.integral_limit,
        )
        raw_torque = (
            bias_torque
            + self.kp * error
            + self.ki * candidate_integral
            - self.kd * velocity
        )

        saturated = abs(raw_torque) > effort_limit
        drives_out_of_saturation = (
            (raw_torque > effort_limit and error < 0.0)
            or (raw_torque < -effort_limit and error > 0.0)
        )
        if not saturated or drives_out_of_saturation:
            self.integral = candidate_integral
        else:
            raw_torque = (
                bias_torque
                + self.kp * error
                + self.ki * previous_integral
                - self.kd * velocity
            )

        return clamp(raw_torque, -effort_limit, effort_limit)


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    joint_ids = [model.joint(name).id for name in JOINT_NAMES]
    qpos_addresses = [int(model.jnt_qposadr[joint_id]) for joint_id in joint_ids]
    dof_addresses = [int(model.jnt_dofadr[joint_id]) for joint_id in joint_ids]
    joint_ranges = [
        (
            float(model.jnt_range[joint_id, 0]),
            float(model.jnt_range[joint_id, 1]),
        )
        for joint_id in joint_ids
    ]
    actuator_ids = [model.actuator(name).id for name in ACTUATOR_NAMES]
    gripper_actuator_id = model.actuator(GRIPPER_ACTUATOR_NAME).id
    effort_limits = [
        max(abs(float(value)) for value in model.actuator_forcerange[actuator_id])
        for actuator_id in actuator_ids
    ]

    for name, joint_id, target in zip(JOINT_NAMES, joint_ids, TARGET_POSITIONS):
        lower, upper = model.jnt_range[joint_id]
        if not lower <= target <= upper:
            raise ValueError(
                f"{name} target {target} rad is outside its "
                f"joint range [{lower}, {upper}] rad"
            )

    controllers = [
        PIDController(*gains, integral_limit)
        for gains, integral_limit in zip(PID_GAINS, INTEGRAL_LIMITS)
    ]
    target_positions = list(TARGET_POSITIONS)
    gripper_position_target = [
        (70.0 / 1000.0 - GRIPPER_CLOSED_WIDTH_MM / 1000.0) / 2.0
    ]
    next_report_time = 1.0

    root = tk.Tk()
    root.title("6-DOF Joint Target Control")
    root.resizable(False, False)
    root.attributes("-topmost", True)
    tk.Label(
        root,
        text="Move a slider to set a joint target (degrees)",
        padx=12,
        pady=8,
    ).pack()

    for index, name in enumerate(JOINT_NAMES):
        lower, upper = joint_ranges[index]

        def update_target(value: str, joint_index: int = index) -> None:
            target_positions[joint_index] = math.radians(float(value))

        slider = tk.Scale(
            root,
            label=name,
            from_=math.degrees(lower),
            to=math.degrees(upper),
            resolution=1,
            orient=tk.HORIZONTAL,
            length=360,
            command=update_target,
        )
        slider.set(math.degrees(target_positions[index]))
        slider.pack(fill=tk.X, padx=12)

    def update_gripper_target(value: str) -> None:
        opening_width = float(value) / 1000.0
        gripper_position_target[0] = (
            opening_width - GRIPPER_CLOSED_WIDTH_MM / 1000.0
        ) / 2.0

    gripper_slider = tk.Scale(
        root,
        label="gripper opening (mm)",
        from_=GRIPPER_CLOSED_WIDTH_MM,
        to=GRIPPER_OPEN_WIDTH_MM,
        resolution=1,
        orient=tk.HORIZONTAL,
        length=360,
        command=update_gripper_target,
    )
    gripper_slider.set(70)
    gripper_slider.pack(fill=tk.X, padx=12)

    with mujoco.viewer.launch_passive(
        model, data, show_right_ui=False
    ) as viewer:
        def simulation_step() -> None:
            nonlocal next_report_time
            if not viewer.is_running():
                root.destroy()
                return

            loop_started = time.monotonic()
            timestep = model.opt.timestep
            ramp = clamp(data.time / RAMP_SECONDS, 0.0, 1.0)
            ramp = ramp * ramp * (3.0 - 2.0 * ramp)

            with viewer.lock():
                mujoco.mj_forward(model, data)
                for index, controller in enumerate(controllers):
                    qpos = qpos_addresses[index]
                    dof = dof_addresses[index]
                    target = target_positions[index] * ramp
                    error = target - float(data.qpos[qpos])
                    data.ctrl[actuator_ids[index]] = controller.update(
                        error=error,
                        velocity=float(data.qvel[dof]),
                        bias_torque=float(data.qfrc_bias[dof]),
                        timestep=timestep,
                        effort_limit=effort_limits[index],
                    )

                data.ctrl[gripper_actuator_id] = gripper_position_target[0]
                mujoco.mj_step(model, data)
            viewer.sync()

            if data.time >= next_report_time:
                errors = [
                    target - float(data.qpos[qpos])
                    for target, qpos in zip(target_positions, qpos_addresses)
                ]
                max_error = max(abs(error) for error in errors)
                print(f"t={data.time:.1f}s  max joint error={max_error:.4f} rad")
                next_report_time += 1.0

            remaining = timestep - (time.monotonic() - loop_started)
            root.after(max(1, round(remaining * 1000)), simulation_step)

        root.after(0, simulation_step)
        root.mainloop()


if __name__ == "__main__":
    main()
