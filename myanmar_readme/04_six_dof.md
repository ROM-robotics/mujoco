# MuJoCo ဖြင့် ၆-DOF Robot Arm စမ်းသပ်ခြင်း

ဒီနမူနာမှာ အဆစ်လှည့် ၆ ခု၊ parallel-jaw gripper နဲ့ torque motor များပါတဲ့
ရိုးရှင်းသော robot arm ကို MJCF XML ဖြင့် ဖော်ပြထားပါတယ်။
အောက်ပါပုံစံအတိုင်း အဆစ်များကို အမည်ပေးထားပါတယ်။

| Joint | လှည့်ဝင်ရိုး | ထိန်းချုပ် actuator |
|---|---|---|
| `joint1` | Z — လက်တံအောက်ခြေ လှည့်ခြင်း | `motor1` |
| `joint2` | Y — ပခုံး | `motor2` |
| `joint3` | Y — တံတောင်ဆစ် | `motor3` |
| `joint4` | X — လက်ကောက်ဝတ် roll | `motor4` |
| `joint5` | Y — လက်ကောက်ဝတ် pitch | `motor5` |
| `joint6` | X — tool အနီးရှိ wrist လှည့်ခြင်း | `motor6` |

အဆစ်ထောင့်များ၏ ယူနစ်မှာ radian ဖြစ်ပြီး PID script မှ motor torque ကို N·m
ဖြင့်တွက်ပါတယ်။ လက်တံ၊ joint limit နဲ့ motor အင်အားများသည် စမ်းသပ်ရန်အတွက်
ရိုးရှင်းအောင် သတ်မှတ်ထားခြင်းဖြစ်ပြီး
စက်ရုပ်အစစ်၏ တိကျသောအတိုင်းအတာ သို့မဟုတ် load rating မဟုတ်ပါ။

## Viewer ဖြင့်ဖွင့်ခြင်း

Terminal ကို repository အမြစ်ဖိုလ်ဒါ (`mujoco/`) မှာဖွင့်ပြီး PID control နှင့်
viewer ကို အောက်ပါ command ဖြင့် run ပါ။

```bash
myanmar_readme/.venv/bin/python myanmar_readme/6dof/pid_joint_control.py
```

ကိုယ်ပိုင် Python environment ကို အသုံးပြုနေပါက `python` ကို အဲဒီ environment
ထဲက Python executable ဖြင့် အစားထိုးပါ။
Terminal လက်ရှိ directory က `myanmar_readme/6dof/` ဖြစ်နေပါက အောက်ပါ command ကို run ပါ။

```bash
../.venv/bin/python pid_joint_control.py
```

Viewer တွင် simulation ကို စတင်/ရပ်နိုင်ပြီး model ကို လှည့်ကြည့်၊ zoom လုပ်နိုင်ပါတယ်။
Script ထဲရှိ `TARGET_POSITIONS` ကို radian ဖြင့် ပြင်ကာ မတူညီသော pose များကို
စမ်းသပ်နိုင်ပါတယ်။

### Slider ဖြင့် joint target ပြောင်းခြင်း

Script ကို run လုပ်လိုက်ပါက robot viewer နဲ့အတူ **6-DOF Joint Target Control**
slider window တစ်ခု ပွင့်လာပါမယ်။ `joint1` မှ `joint6` အထိ slider များကိုရွှေ့ပြီး
target angle ကို ဒီဂရီဖြင့် သတ်မှတ်ပါ။ `gripper opening (mm)` slider က
gripper လက်ချောင်းနှစ်ချောင်းကြား အဖွင့်အကျယ်ကို ၂၀ မှ ၉၀ မီလီမီတာအထိ ပြောင်းပေးပါတယ်။
PID က arm joint target များကို လိုက်ထိန်းပြီး gripper motor က လက်ချောင်းနှစ်ချောင်းကို
အညီအမျှ ဖွင့်/ပိတ်ပေးပါတယ်။

သီးခြား `simulate` viewer ၏ `motor1`–`motor6` control များသည် torque input များသာ
ဖြစ်ပြီး PID target ကို မပြောင်းပါ။ Slider window နဲ့ robot viewer နှစ်ခုစလုံးကို
အပေါ်ပါ Python script က ဖွင့်ပေးတာဖြစ်ပါတယ်။

## Python ဖြင့် motor များထိန်းချုပ်ခြင်း

PID controller သည် joint velocity ကို derivative အဖြစ်သုံးပြီး MuJoCo မှတွက်ပေးသော
bias torque ကို gravity compensation အဖြစ် ထည့်သုံးပါတယ်။ Torque command များကို
actuator ကန့်သတ်ချက်အတွင်းထားပြီး integral windup မဖြစ်အောင် ကာကွယ်ထားပါတယ်။
အသေးစိတ်ရှင်းလင်းချက်ကို [PID control guide](./6dof/pid_joint_control.md) မှာ
ဖတ်နိုင်ပါတယ်။

Actuator များကို တိုက်ရိုက်ထိန်းချုပ်ပါက `data.ctrl` တန်ဖိုးသည် radian မဟုတ်ဘဲ
torque command (N·m) ဖြစ်ပါတယ်။