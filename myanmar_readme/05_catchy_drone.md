# Box-Frame Catchy Drone ကို MuJoCo မှာ Simulation လုပ်ခြင်း

ဒီဥပမာမှာ [box_frame_catchy_drone.xml](./drone/box_frame_catchy_drone.xml)
ထဲရှိ လေးဂီယာပါ square/box-frame drone ကို Python feedback controller
နဲ့တိုးတက်စွာ ထိန်းထားသည့်နည်းကို ပြသထားပါတယ်။
Drone က free joint အသုံးပြုပြီး ကမ္ဘာ့ X၊ Y၊ Z ဝင်ရိုးများပေါ်တွင်
ရွေ့လျားနိုင်ပြီး roll/pitch/yaw ကိုယ်ထည်အနေအထားဖြင့် လှည့်နိုင်ပါတယ်။

## နမူနာတည်ဆောက်ပုံ

XML အဓိကအုပ်စုများ-

| အစု | အမည် | အလုပ် |
|---|---|---|
| Frame | `capture_drone` | 0.8 m × 0.8 m box frame၊ center hub၊ rotor arm များ |
| Root joint | `root_free` | translation နဲ့ orientation တို့ကို free ပြောင်းခွင့် |
| Rotor actuators | `thrust_fl`, `thrust_fr`, `thrust_rl`, `thrust_rr` | rotor sites မှာ body-Z axis တစ်လျှောက် thrust |
| မြေပြင် | `floor` | drone တိုက်မိ/ကြွေမိမှုကို စမ်းသပ်နိုင်သော plane |

Model ရဲ့ root body subtree mass ကို MuJoCo အတွင်းရှိ
`body_subtreemass` မှ runtime တွက်ယူထားပြီး hover force ကို
gravity နဲ့အတူ automatic ပြင်ဆင်ပါတယ်။
ဒီလေ့ကျင့်သင်ခန်းစာက ရိုးရှင်းစေရန် drone ကို `xfrc_applied`
ကနေ world force/torque ဖြင့် ထိန်းထားပါတယ်။
XML actuator များကို နောက်ထပ် rotor ထိန်းချုပ်မှုအတွက် အခြေခံအဖြစ်
သီးသန့်ထားပြီး လက်ရှိသင်ခန်းစာ controller က actuator များကို မသုံးပါ။

## Simulation Script

Simulation ကို [box_frame_catchy_drone.py](./drone/box_frame_catchy_drone.py)
ဖြင့် run ပါ။

Repository root မှ:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python myanmar_readme/drone/box_frame_catchy_drone.py
```

Viewer ပွင့်ပြီး drone ကို target position `(0, 0, 1.8)` m သို့
ငြိမ်ငြိမ်ပျံသန်းအောင် ထိန်းပေးပါတယ်။
Viewer ကိုပိတ်ပြီး simulation ပြီးဆုံးချိန်တွင် MuJoCo က ရပ်ပါမယ်။

Viewer မလိုဘဲ အချိန်နှင့်အတောအတွင်း simulation စစ်ဆေးလိုပါက:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python \
  myanmar_readme/drone/box_frame_catchy_drone.py \
  --headless --seconds 20
```

`--seconds` က headless simulation ၏ အချိန်ကာလကို စက္ကန့်ဖြင့်သတ်မှတ်ပါတယ်။
Terminal ရဲ့ တစ်စက္ကန့်စာ output နမူနာ-

```text
t=1.0s x=0.002m y=-0.001m z=1.623m roll=0.4deg pitch=-0.2deg thrust=42.13N
```

## Controller ဘယ်လိုအလုပ်လုပ်သလဲ

Script တွင် အဆင့်နှစ်ဆင့် controller သုံးထားပါတယ်။

1. **Position controller** —
   Drone ရဲ့ world position မှာ target ကွာဟချက်နှင့် velocity ကို
   နယ်ပယ်တင်ပြီး X/Y/Z force ကိုတွက်ပါတယ်။
2. **Attitude controller** —
   Roll/pitch မှတ်သားချက်နှင့် angular velocity ကိုနှိုင်းပြီး
   body COM မှာ torque တင်ကာ drone ကို တည့်တည့်ညီမထားပါတယ်။

အဓိက ဆက်စပ်အချက်များ-

- `TARGET_POSITION` ကို `(x, y, z)` မီတာဖြင့် ပြောင်းပါ။
- `POSITION_GAINS` က position stiffness ကို တိုးလျှော့ပေးပါတယ်။
- `VELOCITY_GAINS` က overshoot နဲ့ oscillation ကို damping လုပ်ပါတယ်။
- `ATTITUDE_GAINS` က roll/pitch ကို ပြန်ညှိတဲ့ အားကို ထိန်းပါတယ်။
- `ANGULAR_VELOCITY_GAINS` က angular motion ကို damping လုပ်ပါတယ်။
- Script ထဲရှိ force clamp တန်ဖိုးများသည် simulation မှ
  မတည်ငြိမ်စေသော အလွန်ကြီးမားသည့် external force ကို ကန့်သတ်ပေးပါတယ်။

ဥပမာ target ကို +Y 0.5 မီတာနှင့် Z 1.5 မီတာသတ်မှတ်လိုပါက:

```python
TARGET_POSITION = (0.0, 0.5, 1.5)
```

Script ကိုပြင်ပြီးပြန် run ပါ။

## စမ်းသပ်ကြည့်သင့်သည့်ပြုပြင်ချက်များ

- Drone က မြင့်လွန်း/အောက်လွန်းဆိုပါက `POSITION_GAINS[2]`
  သို့မဟုတ် `VELOCITY_GAINS[2]` ကို သေးသေးငယ်ငယ်ချိန်ပါ။
- Drone က position ပတ်ဝိုင်း repeat oscillation ဖြစ်နေရင်
  `VELOCITY_GAINS` ကို တိုးပါ။
- Roll/pitch လှုပ်ရှားမှု ကြီးနေပါက `ATTITUDE_GAINS` ကို တိုးပါ။
- Drone တည့်ညီမှုအဆင်မပြေ၍ လှည့်လဲနေလျှင်
  `ANGULAR_VELOCITY_GAINS` ကို တိုးပါ။

> **သတိပြုရန်:** ဒီ controller က educational demo ဖြစ်ပါတယ်။
> Rotor spin/yaw torque၊ aerodynamic drag သို့မဟုတ် state estimation
> များကို physics အပြည့်အဝ မပါဝင်ပါ။
> အစစ်အမှန် drone flight stack အတွက် မသုံးသင့်ပါ။