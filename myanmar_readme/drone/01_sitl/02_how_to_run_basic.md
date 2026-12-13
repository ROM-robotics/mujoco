# MuJoCo / PX4 SITL အခြေခံ run နည်း

Code blocks တစ်ခုချင်းစီသည် repository path၊ `PYTHONPATH` reset နှင့် venv
activation ပါပြီးသားဖြစ်သည်။ မိမိလိုသော block ကို တစ်ခုချင်း copy/run ပါ။
Interactive viewer သည် ပိတ်သည့်အထိ run သည်။ Headless duration သည် simulation
seconds ဖြစ်ပြီး `test_trials` duration သည် wall-clock seconds ဖြစ်သည်။

## 1. Environment စစ်ရန်

`myanmar_readme/.venv` ရှိပြီးသားဖြစ်ရမည်။ မရှိသေးပါက
[installation guide](../../01_install.md) ကို အရင်လုပ်ပါ။

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python --version
python - <<'PY'
from importlib.metadata import version
for name in ("mujoco", "numpy", "pymavlink"):
    print(name, version(name))
PY
```

စမ်းထားသည့် versions သည် Python 3.11၊ MuJoCo 4.1.0၊ NumPy 2.4.6၊
PyMAVLink 2.4.50 ဖြစ်သည်။ Dependencies လိုသေးပြီး `uv` install လုပ်ထားပါက:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
uv pip install --python myanmar_readme/.venv/bin/python \
  -r myanmar_readme/drone/01_sitl/scripts/requirements-portable.txt
```

## 2. Main XML နှင့် adapter ကို offline စစ်ရန်

ဒီ command က PX4/viewer မဖွင့်ဘဲ XML compile၊ model contract၊ rotor geometry၊
mass/thrust capacity နှင့် parameter export ကို စစ်သည်။

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python myanmar_readme/drone/01_sitl/scripts/drone_adapter.py \
  --config myanmar_readme/drone/01_sitl/scripts/configs/catchy.json \
  --px4-params /tmp/catchy_adapter.env
```

Catchy main model တန်ဖိုးများ:

| အချက် | တန်ဖိုး |
|---|---|
| Model | `myanmar_readme/drone/box_frame_catchy_drone.xml` |
| Body / free joint | `capture_drone` / `root_free` |
| Initial pose | `(0, 0, 0.23)` m၊ yaw `90°` |
| Mass | `3.44432 kg` |
| Physics timestep | `0.002 s` |
| Rotor control range | တစ်ခုလျှင် `0–15 N` |
| PX4 output order | FR, RL, FL, RR (`catchy.json` အစဉ်) |

`scripts/` ထဲက အဟောင်း XML copy ကို current model အဖြစ် မသုံးပါ။
Active config သည် main XML ကို ရည်ညွှန်းထားသည်။

## 3. Standalone feedback controller

PX4 မဖွင့်ဘဲ Python feedback controller ဖြင့် viewer run ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python myanmar_readme/drone/box_frame_catchy_drone.py
```

Window မဖွင့်ဘဲ simulation 20 seconds run ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python myanmar_readme/drone/box_frame_catchy_drone.py --headless --seconds 20
```

ဒီ mode သည် `xfrc_applied` ဖြင့် target `(0, 0, 1.8)` m ကို ထိန်းသည်။
PX4 hover validation အတွက် [automated flight test](05_hover_validation.md) ကို သုံးပါ။

## 4. Catchy PX4 SITL viewer

မူလ Catchy startup parameters နှင့် box-frame viewer ကို run ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
bash myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh --viewer
```

Runner သည် PX4 ကို စပြီး `box_frame_catchy_drone.py --sitl` ကို ခေါ်ပေးသည်။
`box_frame_catchy_drone.py --sitl` ကို တိုက်ရိုက်ခေါ်ပါက PX4 ကို ကိုယ်တိုင်
မစပေးသဖြင့် သီးခြား configure/launch လုပ်ထားသော PX4 process လိုသည်။

Config-based workflow ဖြင့် parameter validation/export နှင့် isolated PX4
working directory သုံးလိုပါက အောက်ပါ alternative ကို ရွေးပါ။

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

Headless connection smoke test ကို simulation 20 seconds run ရန်:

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
  --seconds 20
```

Viewer မသုံးသော ဒီ smoke test က arm/takeoff အလိုအလျောက် မလုပ်ပါ။
`--no-real-time` ထပ်ပေးနိုင်သော်လည်း real-time hover validation အတွက် မသုံးပါ။

## 5. PX4 v1.17 compatibility စစ်ရန်

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python myanmar_readme/drone/01_sitl/scripts/px4_contract.py \
  --px4-dir /home/mr_robot/Desktop/PX4-Autopilot \
  --config myanmar_readme/drone/01_sitl/scripts/configs/catchy.json \
  --output /tmp/catchy_compatibility.json
```

ဒီ tool က source/build versions၊ compiled module configuration၊ generated
uORB declarations၊ PX4 parameter names/ranges နှင့် MAVLink v2 fields ကို စစ်သည်။
Checkout `v1.17.0-23` / build `v1.17.0-20` အတွက် revision warning ရှိပြီး
နှစ်ခုလုံး v1.17 ဖြစ်လျှင် compatible ဖြစ်နိုင်သည်။ Runtime validation ကို
သီးခြား run ရမည်။

## 6. Hexacopter example

Native IMU၊ rangefinder၊ ideal vision odometry နှင့် sparse motor channels
ပါသော model/config ကို viewer ဖြင့် run ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
bash myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --generic \
  --config myanmar_readme/drone/01_sitl/scripts/configs/hexacopter.json \
  --viewer
```

Hex config တွင် `motor_a` မှ `motor_f` အထိ actuator 6 ခုနှင့် output channels
`0, 2, 4, 6, 8, 10` သုံးထားသည်။ အသစ်ထပ်တိုး model အတွက်
[export guide](06_export_adaptors_to_other_mujoco_4.1.0_drones_project.md) ကို ကြည့်ပါ။

## 7. GPS origin ပြောင်းရန်

Runner ၏ `PX4_HOME_*` environment variables က PX4 နှင့် bridge နှစ်ခုလုံးသို့
တူညီသော origin ပေးသည်။ အောက်ပါ block တွင် မိမိ origin ကို ပြောင်းနိုင်သည်။

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
PX4_HOME_LAT=16.8661 \
PX4_HOME_LON=96.1951 \
PX4_HOME_ALT=50 \
bash myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --generic \
  --config myanmar_readme/drone/01_sitl/scripts/configs/catchy.json \
  --viewer
```

Origin ဒေသပြောင်းပါက config ရှိ `magnetic_field_ned_tesla` ကိုလည်း ဒေသနှင့်
ကိုက်ညီအောင် ပြောင်းပါ။ Default magnetic field သည် Yangon setup အတွက်ဖြစ်သည်။

## 8. ရပ်ခြင်းနှင့် port conflicts

Interactive viewer ကိုပိတ်ပါ သို့မဟုတ် runner terminal တွင် `Ctrl+C` နှိပ်ပါ။
tmuxinator သုံးထားပါက [tmux instructions](04_how_to_run_with_tmux.md) ကို ကြည့်ပါ။
Generic mode / hover test မစမီ TCP `4560`၊ UDP `14540`၊ UDP `18570` လွတ်ရမည်။
ဒါကြောင့် အခြား SITL၊ connection trial၊ MAVSDK/MAVROS client တို့ကို အရင်ရပ်ပါ။

Generic runtime directory ကို မသတ်မှတ်လျှင် `/tmp/mujoco_px4_*` အသစ်တစ်ခုစီ
ဖန်တီးပြီး `compatibility.json`, `model.json`, `adapter.env` နှင့် PX4 runtime files
သိမ်းသည်။ မူလ Catchy mode က PX4 build directory ကို သုံးသည်။
