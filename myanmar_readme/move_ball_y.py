import time

import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("simple_v2.xml")
data = mujoco.MjData(model)

ball_id = model.body("ball").id
target_y = float(data.body("ball").xpos[1]) + 1.0
kp = 8.0
kd = 4.0
max_force = 5.0
position_tolerance = 0.005
speed_tolerance = 0.02
reached_target = False

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        if not reached_target:
            y = float(data.body("ball").xpos[1])
            y_speed = float(data.joint("ball_free").qvel[1])
            error = target_y - y

            if (abs(error) < position_tolerance
                    and abs(y_speed) < speed_tolerance):
                data.xfrc_applied[ball_id, :] = 0
                reached_target = True
                print(f"Y target reached: y={y:.3f} m")
            else:
                # Spring-damper control: push toward the target and brake.
                force_y = kp * error - kd * y_speed
                force_y = max(-max_force, min(max_force, force_y))
                data.xfrc_applied[ball_id, :] = 0
                data.xfrc_applied[ball_id, 1] = force_y
                mujoco.mj_step(model, data)

        viewer.sync()
        time.sleep(model.opt.timestep)

