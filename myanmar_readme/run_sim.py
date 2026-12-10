import mujoco

model = mujoco.MjModel.from_xml_path("simple.xml")
data = mujoco.MjData(model)

for _ in range(10000):
    mujoco.mj_step(model, data)

print("Simulation time:", data.time)
print("Ball position:", data.body("ball").xpos.copy())

