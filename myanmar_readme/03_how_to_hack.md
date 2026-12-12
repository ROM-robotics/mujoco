# MuJoCo လက်တွေ့စမ်းသပ်ခန်း

## Q1။ Ball ကို world Y ဝင်ရိုးအတိုင်း +1 m ရွေ့အောင် ဘယ်လိုလုပ်မလဲ။

ဒီဥပမာမှာ အရင်စာတမ်း [02_how_to_use.md](./02_how_to_use.md) ထဲက
`simple.xml` ကို အခြေခံပြီး ဘောလုံးကို physics အတိုင်း လှိမ့်ရွေ့စေပါမယ်။
`equality` constraint မလိုပါ။ ဘောလုံးရဲ့ `freejoint` ကို ထားပြီး COM
(ဘောလုံးဗဟို) မှာ world Y ဦးတည်ချက်အတိုင်း force ပေးကာ target ကို ရောက်တဲ့အခါ
အရှိန်လျော့စေမယ့် Python feedback control ကို သုံးပါမယ်။

### 1. Model ကို ပြင်ဆင်ရန်

`simple.xml` ထဲက ball body ကို အောက်ပါအတိုင်း ပြင်ပါ။ ဘောလုံးကို မြေပြင်ပေါ်မှာ
စတင်စေဖို့ အလယ်ဗဟိုအမြင့်ကို radius နဲ့တူတဲ့ `0.1 m` ထားပြီး `freejoint`
ကို နာမည်ပေးထားပါတယ်။ အရင်ဥပမာထဲက world နဲ့ ball XYZ ဝင်ရိုး `<site>` များကို
မပြောင်းဘဲ ထားပါ။

```xml
<body name="ball" pos="0 0 0.1">
  <freejoint name="ball_free"/>
  <geom name="ball_geom" type="sphere" size="0.1" mass="1"
        friction="1 0.005 0.0001"/>
</body>
```

ဘောလုံးက viewer ထဲကနေ လိမ့်ထွက်မသွားစေဖို့ အရင် `<geom name="ground".../>` ရဲ့
`size` ကို `4 4 0.1` လို့ပြင်ပြီး မြေပြင်ကို ပိုကျယ်အောင်လုပ်ပါ။

### 2. Y ဦးတည်ချက်ကို force ပေး၍ ထိန်းချုပ်ရန်

အောက်ပါ code ကို repository root (`mujoco/`) မှာ `move_ball_y.py` အဖြစ်
သိမ်းပါ။ `simple.xml` ကိုလည်း repository root မှာထားပါ။ Target က စတင်နေရာကနေ
world Y အတိုင်း `+1 m` ဖြစ်ပါတယ်။

```python
import time

import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("simple.xml")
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
```

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python move_ball_y.py
```

`data.xfrc_applied[ball_id, 1]` က ဘောလုံးရဲ့ ဒြပ်ထုဗဟိုမှာ world Y
ဦးတည်ချက်အတိုင်း အားသက်ရောက်စေပါတယ်။ ဘောလုံးဟာ မြေပြင်နဲ့ ပွတ်တိုက်မှုကြောင့်
လှိမ့်သွားပါတယ်။ အဆင့်တိုင်းမှာ အရင်အားကို ရှင်းပြီး အသစ်သတ်မှတ်တဲ့အတွက်
အင်အားဟောင်းတွေ ဆက်လက်ပေါင်းမနေပါဘူး။ `kp * error` က target ဘက်ကိုတွန်းပြီး
`kd * y_speed` က target ကိုနီးလာချိန်မှာ အရှိန်လျှော့ပေးပါတယ်။
စတင်နေရာကနေ `5 mm` အတွင်းရောက်ပြီး အမြန်နှုန်း `0.02 m/s` အောက်ရောက်တဲ့အခါ
simulation ကိုရပ်ကာ Viewer မှာ နောက်ဆုံးအနေအထားကို ပြထားပါတယ်။ ဒါဟာ တိတိကျကျ
`1.000... m` လို့ အာမခံတာမဟုတ်ဘဲ သတ်မှတ်ထားတဲ့ tolerance အတွင်း physics နဲ့
ရောက်အောင်ထိန်းတာဖြစ်ပါတယ်။

### ဒီနည်းလမ်းတွေ ဘာကွာသလဲ

- **Force (`xfrc_applied`):** ဘောလုံးကို force ပေးပြီး physics နဲ့ ရွေ့စေပါတယ်။
  ဒီဥပမာမှာ သုံးထားတာပါ။ ပွတ်တိုက်မှုနည်းရင် လှိမ့်တာထက် လျှောသွားနိုင်လို့
  geom ရဲ့ `friction` ကို ချိန်ညှိပါ။
- **Actuator / `ctrl`:** XML မှာ actuator နဲ့ သူ့ကိုချိတ်ဆက်မယ့် joint ကို
  သတ်မှတ်ပြီးမှ `data.ctrl` ကို သုံးနိုင်ပါတယ်။ `freejoint` ကို သာမန် hinge/slide
  actuator ကဲ့သို့ တိုက်ရိုက်မောင်းနှင်လို့မရပါ။
- **Equality:** Body နှစ်ခုရဲ့ အနေအထား၊ ရွေ့လျားမှု စတာတွေကို ချိတ်ဆက်ပေးတဲ့
  constraint ဖြစ်ပြီး ဘောလုံးကို target ဆီ တွန်းပို့တဲ့ control မဟုတ်ပါ။
- **Position ကို တိုက်ရိုက်ပြောင်းခြင်း:** `qpos` ထဲကို coordinate တန်ဖိုး
  ထည့်တာက ဘောလုံးကို teleport လုပ်သလိုဖြစ်ပါတယ်။ Force နဲ့ friction အပေါ်မူတည်တဲ့
  လက်တွေ့ physics ရွေ့လျားမှုကို မစမ်းသပ်နိုင်ပါ။

`kp`, `kd`, `max_force` တွေက စတင်စမ်းသပ်ဖို့ သတ်မှတ်ထားတဲ့တန်ဖိုးတွေပါ။
ဘောလုံးက target ကိုကျော်ပြီး ယိမ်းထိုးနေရင် `kd` ကို တိုးပါ သို့မဟုတ်
`max_force` ကို လျှော့ပါ။ ရွေ့တာနှေးလွန်းရင် `kp` သို့မဟုတ် `max_force` ကို
နည်းနည်းချင်းတိုးပြီး viewer မှာ ရလဒ်စစ်ဆေးပါ။
