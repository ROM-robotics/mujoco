# MuJoCo အသုံးပြုနည်း

ဒီစာတမ်းမှာ MuJoCo ကို အစပြုအသုံးပြုသူများအတွက် model တစ်ခုကိုဖွင့်ခြင်း၊
simulation လုပ်ခြင်းနှင့် ရလဒ်ကိုကြည့်ရှုခြင်းတို့ကို အဆင့်လိုက်ရှင်းပြထားပါတယ်။
မတပ်ဆင်ရသေးပါက [တပ်ဆင်နည်း](./01_install.md) ကို အရင်ဖတ်ပါ။

## ၁။ MuJoCo အသုံးပြုမှု အခြေခံ

MuJoCo မှာ အဓိကအရာသုံးခုကို သိထားရင် စတင်အသုံးပြုရလွယ်ပါတယ်။

- **Model** (`MjModel`) — ကမ္ဘာ၊ body၊ joint၊ geom နဲ့ actuator စတဲ့ ပုံသေဖွဲ့စည်းပုံများ။
- **Data** (`MjData`) — အချိန်နဲ့အမျှ ပြောင်းလဲနေတဲ့ position၊ velocity၊ force နဲ့ sensor တန်ဖိုးများ။
- **Simulation step** — `mujoco.mj_step(model, data)` က simulation ကို အချိန်အနည်းငယ် ရှေ့တိုးပေးပါတယ်။

Model တွေကို အများအားဖြင့် MuJoCo ရဲ့ XML ပုံစံဖြစ်တဲ့ **MJCF** နဲ့ရေးပါတယ်။
XML ကို MuJoCo ကဖတ်ပြီး `MjModel` အဖြစ် compile လုပ်ကာ `MjData` နဲ့
simulation ကို လုပ်ဆောင်ပါတယ်။

## ၂။ Model ကို Viewer နဲ့ကြည့်ခြင်း

အောက်ပါ XML ကို `simple.xml` အမည်နဲ့ သိမ်းပါ။ မြေပြင်ပေါ်ကို ဘောလုံးတစ်လုံး
ကျလာမယ့် အရိုးရှင်းဆုံး model ဖြစ်ပါတယ်။

```xml
<mujoco model="simple">
  <option timestep="0.002"/>
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="ground" type="plane" size="2 2 0.1"/>
    <!-- World XYZ axes: X red, Y green, Z blue. -->
    <site name="world_x" type="cylinder" size="0.006 0.18"
          pos="0.18 0 0" quat="0.707107 0 0.707107 0" rgba="1 0 0 1"/>
    <site name="world_y" type="cylinder" size="0.006 0.18"
          pos="0 0.18 0" quat="0.707107 -0.707107 0 0" rgba="0 1 0 1"/>
    <site name="world_z" type="cylinder" size="0.006 0.18"
          pos="0 0 0.18" rgba="0 0 1 1"/>
    <body name="ball" pos="0 0 1">
      <freejoint/>
      <geom name="ball_geom" type="sphere" size="0.1" mass="1"/>
      <!-- Ball-local XYZ axes, attached to and moving with the ball. -->
      <site name="ball_x" type="cylinder" size="0.004 0.09"
            pos="0.09 0 0" quat="0.707107 0 0.707107 0" rgba="1 0 0 1"/>
      <site name="ball_y" type="cylinder" size="0.004 0.09"
            pos="0 0.09 0" quat="0.707107 -0.707107 0 0" rgba="0 1 0 1"/>
      <site name="ball_z" type="cylinder" size="0.004 0.09"
            pos="0 0 0.09" rgba="0 0 1 1"/>
    </body>
  </worldbody>
</mujoco>
```

`simple.xml` ကို repository root (`mujoco/`) မှာသိမ်းပါ။ ထို့နောက် repo root
မှ ROS 2 environment ကိုရှင်းပြီး virtual environment ဖွင့်ကာ viewer ကို
စတင်ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python -m mujoco.viewer --mjcf=simple.xml
```

Viewer ထဲမှာ model ကို လှည့်ကြည့်၊ zoom လုပ်ပြီး simulation ကို pause/resume
လုပ်နိုင်ပါတယ်။ Viewer ကိုပိတ်ဖို့ window ကိုပိတ်ပါ။

အနီရောင်က **X**၊ အစိမ်းရောင်က **Y**၊ အပြာရောင်က **Z** ဝင်ရိုးဖြစ်ပါတယ်။
ကမ္ဘာ့ origin မှာရှိတဲ့ ဝင်ရိုးရှည်များက world XYZ reference ဖြစ်ပြီး၊
ဘောလုံးအလယ်ကနေထွက်နေတဲ့ ဝင်ရိုးတိုများက ball body ရဲ့ local XYZ reference
ဖြစ်ပါတယ်။ ဘောလုံးကျပြီး လှည့်သွားတဲ့အခါ local ဝင်ရိုးများက ဘောလုံးနဲ့အတူ
ရွေ့လျား/လှည့်ပတ်ပေမဲ့ world ဝင်ရိုးများက မရွေ့ပါ။ ဒီဝင်ရိုးများကို
collision မသက်ရောက်တဲ့ `<site>` များနဲ့ပြထားတာကြောင့် physics ကို
မပြောင်းလဲစေပါ။

## ၃။ Python ဖြင့် simulation လုပ်ခြင်း

MuJoCo Python package ကို import လုပ်ပြီး XML မှ model ဖတ်ပါ။ အောက်ပါ code ကို
`run_simulation.py` အဖြစ် repository root မှာသိမ်းပါ။

```python
import mujoco

model = mujoco.MjModel.from_xml_path("simple.xml")
data = mujoco.MjData(model)

for _ in range(1000):
    mujoco.mj_step(model, data)

print("Simulation time:", data.time)
print("Ball position:", data.body("ball").xpos.copy())
```

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python run_simulation.py
```

`MjModel.from_xml_path` က XML ကိုဖတ်ပြီး model တည်ဆောက်ပါတယ်။ `MjData(model)`
က စတင်အခြေအနေကိုဖန်တီးပြီး၊ `mj_step` ကို အကြိမ် ၁၀၀၀ ခေါ်တာက
simulation ကို ရှေ့တိုးစေပါတယ်။ `data.body("ball").xpos` က ဘောလုံးရဲ့
ကမ္ဘာ့ကိုဩဒိနိတ်ကို ပေးပါတယ်။ MuJoCo Python မှာ အစိတ်အပိုင်းအမည်ကို
`data.body("ball")` ကဲ့သို့ ရှာနိုင်တာကြောင့် အစဉ်အလိုက် နံပါတ်များကို
ခန့်မှန်းသုံးစရာမလိုပါ။

> **သတိပြုရန်:** MuJoCo မှပြန်ရတဲ့ array အများစုဟာ data ထဲကို တိုက်ရိုက်
> ချိတ်ဆက်ထားတဲ့ view များဖြစ်ပါတယ်။ နောက်မှအသုံးပြုဖို့ တန်ဖိုးကိုသိမ်းမယ်ဆိုရင်
> `.copy()` လုပ်ပါ။

## ၄။ Python code မှတစ်ဆင့် Viewer နဲ့အတူ run ခြင်း

Simulation လည်ပတ်နေစဉ် viewer ထဲမှာ အခြေအနေကို တိုက်ရိုက်ကြည့်လိုပါက
အောက်ပါပုံစံကို အသုံးပြုနိုင်ပါတယ်။ `view_simulation.py` အဖြစ် repository
root မှာသိမ်းပြီး run ပါ။

```python
import time

import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("simple.xml")
data = mujoco.MjData(model)

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
```

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python view_simulation.py
```

`launch_passive` သည် viewer ကိုဖွင့်ထားစဉ် ကိုယ်ပိုင် Python code ကိုလည်း
ဆက်လက်လုပ်ဆောင်ခွင့်ပေးပါတယ်။ `mj_step` က physics ကိုတွက်ပြီး `viewer.sync()`
က viewer ပေါ်ရှိပုံရိပ်ကို update လုပ်ပေးပါတယ်။ macOS မှာ passive viewer
အတွက် သီးသန့် launcher လိုအပ်နိုင်တာကြောင့် [Python Viewer စာတမ်း](https://mujoco.readthedocs.io/en/stable/python.html#interactive-viewer)
ကိုကြည့်ပါ။

## ၅။ Model ပြင်ဆင်ရာတွင် သိထားသင့်သည့်အချက်များ

- `<worldbody>` အတွင်းမှာ မြေပြင်၊ အလင်းရောင်နဲ့ body များကို သတ်မှတ်ပါတယ်။
- `<body>` အတွင်းက `<geom>` က ပုံသဏ္ဌာန်နှင့် collision ကို သတ်မှတ်ပါတယ်။
- ရွေ့လျားနိုင်တဲ့ body တစ်ခုမှာ သင့်တော်တဲ့ joint လိုအပ်ပါတယ်။ ဥပမာ
  `<freejoint/>` က body ကို လွတ်လပ်စွာ ရွေ့လျား၊ လှည့်နိုင်စေပါတယ်။
- Position သည် မီတာ၊ အချိန်သည် စက္ကန့်ဖြစ်ပြီး MuJoCo ရဲ့ ပုံမှန်စနစ်မှာ
  အရှည်၊ ထုထည်၊ အချိန်တို့၏ ယူနစ်များကို ကိုက်ညီစွာ အသုံးပြုပါ။
- `timestep` ကို အလွန်ကြီးထားပါက simulation မတည်ငြိမ်နိုင်ပါတယ်။ မော်ဒယ်ရဲ့
  ရွေ့လျားမှုနဲ့ တိုက်မှုများအပေါ်မူတည်ပြီး အဆင့်ငယ်ငယ်နဲ့ စမ်းသပ်ပါ။
- Motor သို့မဟုတ် actuator ပါတဲ့ model ကိုထိန်းချုပ်ရာမှာ control value ကို
  `data.actuator("motor").ctrl = 1.0` ကဲ့သို့ သတ်မှတ်နိုင်ပါတယ်။ `"motor"`
  အမည်ကို ကိုယ့် XML ထဲက actuator အမည်နဲ့ အစားထိုးပါ။ Actuator မရှိတဲ့
  model မှာ control သတ်မှတ်လို့မရပါ။

## ၆။ မကြာခဏကြုံရသော ပြဿနာများ

| ပြဿနာ | စစ်ဆေးရန် |
|---|---|
| `ModuleNotFoundError: No module named 'mujoco'` | MuJoCo ကိုတပ်ဆင်ထားတဲ့ Python environment ကို အသုံးပြုနေကြောင်း စစ်ဆေးပြီး [တပ်ဆင်နည်း](./01_install.md) ကိုကြည့်ပါ။ |
| XML ဖတ်မရကြောင်း error ပြခြင်း | `simple.xml` လမ်းကြောင်း၊ XML tag အဖွင့်/အပိတ်နဲ့ attribute များကို စစ်ဆေးပါ။ |
| Model ထဲက body သို့မဟုတ် actuator အမည်ရှာမရခြင်း | XML ထဲရှိ `name` နဲ့ Python ထဲမှာသုံးတဲ့အမည် တိတိကျကျတူညီကြောင်း စစ်ပါ။ |
| Viewer မပွင့်ခြင်း | Desktop graphical environment နဲ့ graphics driver ရှိကြောင်း စစ်ဆေးပါ။ Headless စက်မှာ viewer မဟုတ်ဘဲ viewer မပါသော simulation ကို run နိုင်ပါတယ်။ |

ပိုမိုသိရှိလိုပါက [တရားဝင် MuJoCo စာတမ်း](https://mujoco.readthedocs.io/en/stable/),
[Python tutorial notebook](https://colab.research.google.com/github/google-deepmind/mujoco/blob/main/python/tutorial.ipynb)
နဲ့ repository ရှိ `model/` နမူနာများကို လေ့လာပါ။
