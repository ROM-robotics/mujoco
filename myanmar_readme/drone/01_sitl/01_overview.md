# PX4 / MuJoCo SITL ခြုံငုံသုံးသပ်ချက်

လက်ရှိ code သည် MuJoCo physics/sensors နှင့် PX4 flight controller ကို
MAVLink ဖြင့် ချိတ်ဆက်ထားသော Software-In-the-Loop (SITL) ဖြစ်သည်။ Catchy quad
နှင့် config အမည်/rotor channel မတူသော hexacopter တွင် hover၊ disturbance recovery၊
landing/disarm ကို စမ်းပြီးဖြစ်သည်။

## Environment နှင့် စမ်းထားသည့် version

| အချက် | တန်ဖိုး |
|---|---|
| Repository | `~/Desktop/Git/mujoco` |
| Python environment | `myanmar_readme/.venv` / Python 3.11 |
| MuJoCo | `4.1.0` |
| NumPy / PyMAVLink | စမ်းထားသည့် version `2.4.6` / `2.4.50` |
| PX4 directory | `/home/mr_robot/Desktop/PX4-Autopilot` |
| PX4 checkout | `v1.17.0-23-g505a10dabb` |
| စမ်းထားသည့် PX4 binary | `v1.17.0-20-gdd6c361cf7` |

Checkout နှင့် build revision မတူခြင်းကို compatibility report က warning ပြသည်။
လက်ရှိ runtime results သည် အထက် binary အတွက်ဖြစ်သည်။ Environment စတင်တပ်ဆင်ရန်
[installation guide](../../01_install.md) နှင့်
[portable requirements](scripts/requirements-portable.txt) ကို ကြည့်ပါ။

## Architecture

```text
MuJoCo model / native sensors
  → MuJoCoPX4Adapter → MAVLink 2 / TCP 4560
  → PX4 simulator_mavlink → uORB sensors → estimator / controllers
  → control allocator → actuator_motors → pwm_out_sim → actuator_outputs_sim
  → HIL_ACTUATOR_CONTROLS → configured MuJoCo actuators

QGroundControl ↔ PX4 MAVLink UDP 14550
Offboard client ↔ PX4 MAVLink UDP 14540
Optional ROS 2 ↔ XRCE-DDS Agent ↔ PX4 uxrce_dds_client ↔ selected uORB topics
```

MuJoCo bridge က sensor data နှင့် ground truth ကို ပို့သည်။ SITL mode တွင် motor
commands ကို PX4 မှသာ ရယူသည်။ uORB သည် PX4 အတွင်းက bus ဖြစ်ပြီး Python process
က uORB ကို တိုက်ရိုက် publish မလုပ်ပါ။

uXRCE-DDS သုံးနေပြီး လိုသော topics များ PX4 `dds_topics.yaml` ထဲ ပါပြီးသားဆို
DDS bridge ထပ်ရေးရန် မလိုပါ။ ROS 2 application သုံးသည့်အခါ Agent၊ matching
`px4_msgs` နှင့် QoS ကို စစ်ရန်လိုသည်။ လက်ရှိ MAVLink SITL run ရန် DDS မလိုပါ။

## Run modes

| Mode | Entry point | Controller / behavior |
|---|---|---|
| Standalone | `box_frame_catchy_drone.py` | Built-in `xfrc_applied` feedback controller၊ target `(0, 0, 1.8)` m |
| Catchy SITL | `run_px4_sitl.sh --viewer` | PX4 + Catchy viewer၊ မူလ Catchy startup parameters |
| Configurable SITL | `run_px4_sitl.sh --generic --config ...` | Model validation၊ parameter export၊ isolated PX4 runtime directory |
| QGC connection trial | `bash myanmar_readme/drone/test_trials ...` | tmuxinator မှ PX4 + viewer + QGC စပြီး connection စစ်သည် |
| Automated flight trial | `run_px4_sitl.sh --generic-hover-test ...` | Arm → takeoff → hover → optional push/recovery → land → disarm |

Runner က PX4 process ကို စတင်ပြီး MuJoCo bridge ကို ချိတ်ပေးသည်။ Viewer ပိတ်ခြင်း၊
trial ပြီးခြင်း သို့မဟုတ် interrupt ဖြစ်ခြင်းတွင် runner ၏ PX4 process ကို ရှင်းပေးသည်။
Mode မတူသည့် commands ကို တစ်ပြိုင်နက် မဖွင့်ဘဲ တစ်ခုချင်း ရွေး run ပါ။

## Catchy model

အသုံးပြုနေသော model သည် [box_frame_catchy_drone.xml](../box_frame_catchy_drone.xml)
ဖြစ်ပြီး `capture_drone` / `root_free`၊ initial Z `0.23 m`၊ yaw `90°`၊ mass
`3.44432 kg`၊ timestep `0.002 s`၊ rotor 4 ခု / `0–15 N` နှင့် yaw reaction torque ပါသည်။
`scripts/box_frame_catchy_drone.xml` သည် အဟောင်း copy ဖြစ်ပြီး လက်ရှိ launcher ၏
default model မဟုတ်ပါ။ ထို copy တွင် initial Z `1.2 m` နှင့် yaw torque မပါသည့်
actuators ရှိသဖြင့် model အသစ် export လုပ်ရန် main model/config ကို အသုံးပြုပါ။

Propeller animation သည် armed idle တွင် ဖြည်းဖြည်းလည်ပြီး motor output မြင့်လာလျှင်
ပိုမြန်လည်သည်။ Disarm/actuator timeout တွင် ရပ်သည်။ Visual spin rate သည် physics
motor RPM တိုင်းတာချက် မဟုတ်ပါ။

## အမြန်စတင်ရန်

PX4 + Catchy viewer + QGC ကို ဖွင့်ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
tmuxinator start -p myanmar_readme/.tmuxinator/02_catchy_only/01_catchy_only.yml
```

QGC မပါဘဲ config-based Catchy SITL viewer ကို ဖွင့်ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
bash myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --generic \
  --config myanmar_readme/drone/01_sitl/scripts/configs/catchy.json \
  --viewer
```

## လက်ရှိ support နှင့် validation

- World frames: ENU/NWU/NED၊ body frames: FLU/FRD။
- Rigid fixed multicopters၊ site-force rotor actuators 4–12 ခု၊ configurable
  output channels၊ native/derived IMU၊ optional downward rangefinder/ideal vision။
- IMU 250 Hz၊ GPS 10 Hz၊ ground truth/optional sensors 50 Hz (simulation time)။
- Actuator commands ကို wall-clock `0.5 s` အထိ hold လုပ်ပြီး timeout/disarm တွင်
  controls zero လုပ်သည်။ Model time နောက်ပြန် reset ဖြစ်ပါက PX4 နှင့် bridge ကို
  တွဲ restart လုပ်ရန် error ပြသည်။
- Tests 67 ခု၊ quad/hex hover/recovery၊ runtime uORB snapshots နှင့် exported
  package connection စမ်းထားသည်။ [ရလဒ်များ](05_hover_validation.md) တွင် ကြည့်ပါ။

SITL သည် software flight stack နှင့် model physics ကို စမ်းသည်။ Physical flight
controller သုံးသော HITL၊ real motors/ESCs၊ VTOL၊ fixed-wing နှင့် live ROS 2/DDS
validation သည် ဒီနေရာက စမ်းပြီးသော scope ထဲ မပါပါ။

## စာတမ်းလမ်းညွှန်

1. [Basic run commands](02_how_to_run_basic.md)
2. [လက်ရှိ module/API design](03_refactor.md)
3. [tmuxinator နှင့် connection trials](04_how_to_run_with_tmux.md)
4. [Hover/recovery validation](05_hover_validation.md)
5. [အခြား drone project သို့ export လုပ်ခြင်း](06_export_adaptors_to_other_mujoco_4.1.0_drones_project.md)
