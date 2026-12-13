# SITL လုပ်ဆောင်နည်း

ဒီစာတမ်းမှာ [box_frame_catchy_drone.xml](./scripts/box_frame_catchy_drone.xml)
ကို MuJoCo တွင် runပုံ၊ SITL architecture ထဲသို့ ထည့်သွင်းမည့်အဆင့်နှင့်
ပြင်ဆင်ရမည့်အချက်များကို ရှင်းပြထားသည်။

> လက်ရှိ PX4/SITL bridge ကို implementation မလုပ်ရသေးပါ။
> အောက်ပါအဆင့်များသည် MuJoCo model ကို standalone simulation အဖြစ်
> စတင်စစ်ဆေးခြင်းနှင့် PX4 bridge အတွက် ပြင်ဆင်ခြင်းဖြစ်သည်။

## လိုအပ်သောပစ္စည်းများ

Terminal ကို `mujoco/` repository root တွင်ဖွင့်ပြီး virtual environment ကို
စစ်ဆေးပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python --version
python -c "import mujoco; print(mujoco.__version__)"
```

Project Python dependencies ကို [requirments.txt](../../requirments.txt) မှ install လုပ်နိုင်သည်။
`uv` ကိုစတင်အသုံးပြုမည့် environment များအတွက်:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
uv pip install --python myanmar_readme/.venv/bin/python \
  -r myanmar_readme/requirments.txt
```

မူလ `pip`-enabled environment အတွက်လည်း:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python -m pip install -r myanmar_readme/requirments.txt
```

ပရောဂျက် environment မှာ Python 3.11 နှင့် MuJoCo 4.1.0 ဖြစ်ရမည်။
PX4 1.17 bridge ကို နောက်ဆုံးထည့်မည်ဆိုပါက ထပ်မံလိုအပ်သော Python
package သို့မဟုတ် PX4 SITL binary ကို သင့်လျော်အောင်တပ်ဆင်ရမည်။

## 1. SITL drone model ကို သီးခြားစစ်ဆေးခြင်း

အောက်ပါ command ဖြင့် XML ကို compile ပြီး model အချက်အလက်ကို
ထုတ်နိုင်သည်။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python - <<'PY'
import mujoco

xml_path = "myanmar_readme/drone/01_sitl/scripts/box_frame_catchy_drone.xml"
model = mujoco.MjModel.from_xml_path(xml_path)
data = mujoco.MjData(model)

drone_id = model.body("capture_drone").id
print("bodies:", model.nbody)
print("geometries:", model.ngeom)
print("actuators:", model.nu)
print("free joint coordinates:", model.nq)
print("drone mass:", model.body_subtreemass[drone_id])
print("initial position:", data.qpos[:3].copy())
PY
```

မူလ model တန်ဖိုးများ-

| အချက် | တန်ဖိုး |
|---|---|
| Drone name | `capture_drone` |
| Free joint | `root_free` |
| Initial position | `(0, 0, 1.2)` m |
| Actuator | `thrust_fl`, `thrust_fr`, `thrust_rl`, `thrust_rr` |
| Actuator range | `0` မှ `15` N |
| Body total mass | runtime တွက်ချက်ထားသော `4.3003 kg` |
| Physics timestep | `0.002` seconds |

## 2. Standalone viewer ဖြင့် run ခြင်း

SITL copy ကို standalone viewer ဖြင့် စစ်နိုင်ရန်
အောက်ပါ Python code ကို `view_model.py` အဖြစ်သိမ်းပါ။

```python
import time
from pathlib import Path

import mujoco
import mujoco.viewer


MODEL_PATH = Path("myanmar_readme/drone/01_sitl/scripts/box_frame_catchy_drone.xml")

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
```

Run command-

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/01_sitl/view_model.py
```

ဒီ phase တွင် actuator များကို set မထားသဖြင့် drone က
အလေးချိန်အောက်သို့ကျမည်။ Collision/floor geometry၊ model
orientation၊ frame size များကို viewer ထဲတွင် စစ်နိုင်သည်။

## 3. မူလ feedback controller ဖြင့် run ခြင်း

လက်ရှိ [box_frame_catchy_drone.py](../box_frame_catchy_drone.py)
သည် parent directory ရှိ XML ကို default ထားပြီး
`xfrc_applied` ဖြင့် position/attitude control လုပ်သည်။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py
```

ဒီ command က viewer window ဖွင့်ပြီး user ပိတ်တဲ့အထိ simulation ကို run ပါတယ်။
Viewer မလိုဘဲ terminal ကနေ အချိန်ကန့်သတ်ပြီး စမ်းလိုပါက အောက်ပါ headless
command ကို သီးခြား run ပါ။ `--seconds 20` ကြောင့် simulation က ၂၀ စက္ကန့်နောက်
ရပ်ပြီး window မဖွင့်ပါ။ ဒီ command နှစ်ခုက ရွေးချယ်စရာနှစ်မျိုးဖြစ်လို့
တစ်ခါတည်းဆက်တိုက် run ဖို့ မဟုတ်ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py \
  --headless --seconds 20
```

ဒါဟာ PX4 SITL မဟုတ်ဘဲ drone model ပြင်ဆင်မှုကို စစ်ဆေးရန်
standalone controller အဆင့်ဖြစ်သည်။

## tmuxinator ဖြင့် Catchy Drone တစ်ခုတည်း စတင်ရန်

PX4 သို့မဟုတ် အခြား drone များမပါဘဲ Catchy Drone viewer တစ်ခုတည်းကို
tmuxinator ဖြင့် စတင်နိုင်သည်။ အောက်ပါ command များကို repository root မှ run ပါ။

စတင်ရန်:

```bash
cd "$(git rev-parse --show-toplevel)"
tmuxinator start -p myanmar_readme/.tmuxinator/02_catchy_only/01_catchy_only.yml
```

ရပ်ရန်:

```bash
tmux kill-session -t "B Y N T E C H"
```

## 3.1 box-frame script မှ PX4 SITL mode

လက်ရှိ box-frame script ကို standalone controller မဖယ်ဘဲ
`--sitl` option ဖြင့် PX4 1.17 SITL bridge mode သို့ရောက်နိုင်သည်။
SITL mode တွင် built-in feedback controller ကို အသုံးမပြုဘဲ
PX4 actuator controls ကို MuJoCo actuator အဖြစ်သုံးသည်။

All-in-one PX4 1.17 MuJoCo bridge runner:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --seconds 20
```

Runner အားမသုံးဘဲ သီးခြား PX4 1.17 process ကို port 4560 တွင်
စတင်ပြီးနောက် box-frame script ကို SITL mode တွင် run:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py \
  --sitl \
  --headless \
  --seconds 20
```

Interactive SITL viewer:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py --sitl
```

Fast SITL smoke test:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py \
  --sitl \
  --headless \
  --no-real-time \
  --seconds 8
```

GPS origin ပြောင်းလျှင်:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py \
  --sitl \
  --headless \
  --latitude 16.8661 \
  --longitude 96.1951 \
  --altitude 50
```

## 4. SITL bridge ရေးမည့်အဆင့်

SITL အကောင်အထည်ဖော်ရာတွင် standalone feedback controller ကို
ဖယ်ရှားပြီး PX4 ကို authoritative controller အဖြစ်ထားရမည်။
Controller စနစ် နှစ်မျိုးကို တစ်ပြိုင်တည်းမသုံးရပါ။

Bridge process တွင် လိုအပ်သောအလုပ်များ-

- MuJoCo မှ drone state၊ quaternion၊ velocity၊ angular velocity
  နှင့် motor actuator state ကိုဖတ်ခြင်း။
- MuJoCo data ကို PX4/NED coordinate သို့ပြောင်းခြင်း။
- PX4/SITL actuator output ကို rotor 4 ခုအလိုက်ပြောင်းခြင်း။
- `data.ctrl[actuator_id]` သို့ normalized motor output ကို
  thrust အဖြစ်သတ်မှတ်ခြင်း။
- Model reset၊ kill switch၊ disarm၊ pause/resume state ကို
  viewer နှင့် bridge နှစ်ခုစလုံးကိုက်ညီအောင်လုပ်ခြင်း။
- MuJoCo physics နှင့် PX4 network time ကို
  real-time/simulator time ဖြင့် synchronize လုပ်ခြင်း။

## 5. XML တွင် ပြင်ဆင်ရမည့်အချက်များ

XML ကို SITL actuator physics အတွက် အောက်ပါအချက်များဖြည့်ရမည်။

- Rotor actuator ကို normalized thrust/rpm သို့မဟုတ် physical
  thrust Newton အဖြစ်ပြောင်းပါ။
- Rotor-specific clockwise/counter-clockwise yaw moment ကို
  XML actuator သို့ထည့်ပါ။
- Motor arm မရှိလျှင် zero thrust ဆိုသော safe default သတ်မှတ်ပါ။
- Sensor site များကို drone body အတွင်း IMU၊ GPS၊ barometer
  တင်ရန်ရွေးထားပါ။
- Battery၊ motor time constant နှင့် thrust lag ကိုစမ်းသပ်လိုပါက
  actuator bias/filter ကိုထည့်နိုင်သည်။
- Floor geometry ကို PX4 takeoff/landing terrain အနေနှင့်
  သတ်မှတ်ပြီး initial altitude ကို 1.2 m တွင်ထားပါ။

## 6. Coordinate conversion စမ်းသပ်ရန်

PX4 uses north-east-down (NED/FRD) ဖြစ်ပြီး MuJoCo
model coordinate သည် Z-up ဖြစ်သည်။

| အချက် | MuJoCo | PX4 |
|---|---|---|
| Position | `(x, y, z)`, Z-up | north/east/down |
| Rotation | quaternion/body rotation | PX4 convention |
| Roll | X axis rotation | PX4 sign convention |
| Pitch | Y axis rotation | PX4 sign convention |
| Yaw | Z axis rotation | heading convention |

အနည်းဆုံး unit test များ-

```text
MuJoCo position (1, 0, 1.8) ->
PX4 position/telemetry ရဲ့ east/north/down များကိုစစ်ခြင်း

Zero attitude ->
roll/pitch/yaw = 0

90-degree yaw ->
expected heading 90 degrees၊ yaw sign မှန်ကန်ခြင်း

Positive MuJoCo Z/negative PX4 D ->
PX4 altitude နှင့် MuJoCo Z ကိုတူညီစွာပြောင်းခြင်း
```

## 7. SITL အောင်မြင်မှုစစ်ခြင်း

အောင်မြင်ရမည့် စမ်းသပ်အဆင့်များ-

1. MuJoCo viewer မှ model compile/run ဖြစ်ခြင်း။
2. PX4 မှ IMU sensor data ရရှိခြင်း။
3. PX4/SITL motor output ကို rotor actuator တွင်ရရှိခြင်း။
4. All motors zero state နှင့် disarmed state ဖြစ်ခြင်း။
5. Arm လုပ်ပြီးမှသာ total thrust တိုးခြင်း။
6. PX4 EKF estimate ကို MuJoCo truth state နှင့်ကိုက်ညီအောင်စစ်ခြင်း။
7. Hover position ကို PX4 position hold ဖြင့်စစ်ခြင်း။
8. Land/RTL/disarm/restart ကို ပြန်လုပ်နိုင်ခြင်း။

PX4 motor output ကို arm မလုပ်သေးလျှင် MuJoCo
physics ကို stop လုပ်ပြီး actuator အားလုံးကို zero reset
လုပ်ရမည်။

## 8. အမြန် command မှတ်စု

အောက်ပါ command များကို တစ်ခုချင်း run ပါ။ Viewer mode နဲ့ headless mode က
အစားထိုးရွေးချယ်စရာများဖြစ်ပါတယ်။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python -c 'import mujoco; m=mujoco.MjModel.from_xml_path("myanmar_readme/drone/01_sitl/scripts/box_frame_catchy_drone.xml"); print(m.nbody, m.ngeom, m.nu)'
```

XML ကိုစစ်ဆေးပြီးနောက် viewer ဖြင့်ကြည့်လိုပါက ဒီ command ကို သီးခြား run ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py
```

Viewer မလိုဘဲ headless စမ်းသပ်လိုပါက အပေါ်က command အစား ဒီ command ကို run ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py \
  --headless --seconds 20
```

SITL integration ကို အောင်မြင်ရန် MuJoCo standalone model
စစ်ဆေးမှု၊ actuator mapping၊ coordinate conversionနှင့် PX4
transport အဆင့်များကို တစ်ဆင့်ချင်း pass/fail စစ်ရမည်။