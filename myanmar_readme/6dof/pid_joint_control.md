# ၆-DOF Robot Arm: `pid_joint_control.py` ရှင်းလင်းချက်

ဒီစာတမ်းမှာ `pid_joint_control.py` က robot model ကိုဖွင့်ခြင်း၊ joint target များကို
slider မှဖတ်ခြင်း၊ PID torque တွက်ခြင်းနဲ့ MuJoCo ကို step လုပ်ခြင်းတို့ကို
ရှင်းပြထားပါတယ်။ စမ်းသပ်မည့် MJCF model က `six_dof_arm.xml` ဖြစ်ပါတယ်။

## Run လုပ်ခြင်း

Repository အမြစ် (`mujoco/`) မှ —

```bash
myanmar_readme/.venv/bin/python myanmar_readme/6dof/pid_joint_control.py
```

Terminal က `myanmar_readme/6dof/` ထဲမှာရှိပါက —

```bash
../.venv/bin/python pid_joint_control.py
```

Robot viewer နဲ့ **6-DOF Joint Target Control** window နှစ်ခု ပွင့်လာပါမယ်။
`joint1`–`joint6` slider များက target angle ကို ဒီဂရီဖြင့် သတ်မှတ်ပေးပြီး
`gripper opening (mm)` slider က လက်ချောင်းကြား အဖွင့်အကျယ်ကို ၂၀–၉၀ mm အတွင်း
သတ်မှတ်ပေးပါတယ်။

## Control flow

```mermaid
flowchart TD
    A([စတင်]) --> B["six_dof_arm.xml ကိုဖတ်၍ MjModel / MjData ဖန်တီး"]
    B --> C["Joint ID, qpos/qvel address,<br/>actuator ID နှင့် force limit များရှာ"]
    C --> D["PID controller ၆ ခုနှင့် target များစတင်သတ်မှတ်"]
    D --> E["Tkinter slider များဖန်တီး<br/>joint angle: degree<br/>gripper opening: mm"]
    E --> F["MuJoCo viewer ဖွင့်"]
    F --> G["simulation_step ကို timestep တိုင်းခေါ်"]
    G --> H["viewer.lock အတွင်း mj_forward<br/>လက်ရှိ qpos, qvel, qfrc_bias ဖတ်"]
    H --> I["စတင်ချိန်မှာ target ကို<br/>0.8 s smooth ramp လုပ်"]
    I --> J["Joint တစ်ခုစီအတွက် error = target - q"]
    J --> K["PID + bias torque တွက်<br/>integral windup ကာကွယ်"]
    K --> L["Torque ကို actuator force limit<br/>အတွင်းကန့်သတ်ပြီး data.ctrl သတ်မှတ်"]
    E -. "slider တန်ဖိုးကို mm မှ m သို့ပြောင်း" .-> M["Gripper position target သတ်မှတ်"]
    M --> N["gripper_motor ကို data.ctrl ထဲသတ်မှတ်"]
    L --> O["mujoco.mj_step(model, data)"]
    N --> O
    O --> P["viewer.sync နှင့် error ကို<br/>တစ်စက္ကန့်တစ်ကြိမ်ပြ"]
    P --> G

    classDef setup fill:#dbeafe,stroke:#2563eb,color:#172554,stroke-width:2px
    classDef ui fill:#fce7f3,stroke:#db2777,color:#500724,stroke-width:2px
    classDef control fill:#dcfce7,stroke:#16a34a,color:#052e16,stroke-width:2px
    classDef physics fill:#ffedd5,stroke:#ea580c,color:#431407,stroke-width:2px
    classDef output fill:#ede9fe,stroke:#7c3aed,color:#2e1065,stroke-width:2px
    class A,B,C,D setup
    class E,F,M ui
    class G,H,I,J,K,L,N control
    class O physics
    class P output
```

## PID တွက်ချက်ပုံ

Joint တစ်ခုစီအတွက် controller က လက်ရှိ joint position `q`, velocity `q̇` နဲ့
target position `q_target` ကိုဖတ်ပါတယ်။ Error နဲ့ torque ကို အောက်ပါပုံစံဖြင့်
တွက်ပါတယ်။

```text
error = q_target - q
integral = clamp(integral + error * timestep, -integral_limit, integral_limit)
raw_torque = qfrc_bias + kp * error + ki * integral - kd * q_velocity
torque = clamp(raw_torque, -effort_limit, effort_limit)
```

- **P term** (`kp * error`) က position error အပေါ်မူတည်ပြီး joint ကို target ဆီ
  တွန်းပေးပါတယ်။
- **I term** (`ki * integral`) က အချိန်ကြာပြီး ကျန်နေတဲ့ error ကို လျှော့ပေးပါတယ်။
  Integral တန်ဖိုးကို ကန့်သတ်ထားပြီး torque saturation ဖြစ်နေချိန်မှာ error က
  saturation ကို ပိုဆိုးစေပါက integral ကို မတိုးစေပါ။ ဒါက integral windup ကို
  ကာကွယ်ပါတယ်။
- **D term** (`-kd * q_velocity`) က လှုပ်ရှားမှုကို တားဆီးပေးပါတယ်။ Position
  target ပြောင်းသည့်အခါ target ရဲ့ derivative ကို မသုံးဘဲ joint velocity ကိုသုံးတာကြောင့်
  derivative kick ကို ရှောင်ပါတယ်။
- `data.qfrc_bias` က MuJoCo တွက်ပေးတဲ့ bias force ဖြစ်ပြီး gravity နဲ့ velocity ကြောင့်
  ဖြစ်တဲ့ Coriolis/centrifugal effect များ ပါဝင်ပါတယ်။ Script က ဒီတန်ဖိုးကို
  feed-forward compensation အဖြစ် torque ထဲ ထည့်ပါတယ်။
- နောက်ဆုံး torque ကို XML ရှိ actuator တစ်ခုချင်းစီ၏ `forcerange` အတွင်း
  ကန့်သတ်ထားပါတယ်။

Joint position နဲ့ velocity တို့၏ unit သည် radian နှင့် radian/second ဖြစ်ပြီး
motor torque သည် N·m ဖြစ်ပါတယ်။ `PID_GAINS` ထဲက `(kp, ki, kd)` တန်ဖိုးများသည်
joint တစ်ခုချင်းစီအတွက် သီးခြားဖြစ်ပါတယ်။

## Slider နှင့် gripper

Tkinter ရှိ `joint1`–`joint6` slider များက ဒီဂရီတန်ဖိုးကို
`math.radians()` ဖြင့် radian ပြောင်းပြီး `target_positions` ထဲ သိမ်းပါတယ်။
PID simulation loop က အဲဒီ target ကို နောက် step တွေမှာ ဖတ်ပြီး torque ကို
ပြန်တွက်ပါတယ်။

Gripper slider သည် finger နှစ်ချောင်းကြားရှိ opening width ကို မီလီမီတာဖြင့်
သတ်မှတ်ပါတယ်။ XML ရှိ လက်ချောင်းများ၏ အနီးဆုံးအကွာအဝေးသည် joint displacement
သုညတွင် ၂၀ mm ဖြစ်ပြီး joint တစ်ခုချင်းစီ ရွေ့သည့်အကွာအဝေးကို အညီအမျှခွဲထားပါတယ်။

```text
finger displacement (m) = (opening_width (m) - 0.020) / 2
```

`gripper_motor` သည် MuJoCo `<position>` actuator ဖြစ်ပါတယ်။ ဒါကြောင့် arm joint
၆ ခုလို Python PID မသုံးဘဲ XML ထဲက position gain နဲ့ force limit အတိုင်း
gripper ကို ထိန်းပါတယ်။ `gripper_coupling` equality က ဘယ်/ညာ finger များကို
အညီအမျှ ရွေ့စေပါတယ်။

## သတိပြုရန်

- စတင်ချိန်ရှိ pose ကို `RAMP_SECONDS` အတွင်း smooth ramp လုပ်ပါတယ်။ စတင်ပြီးနောက်
  slider target ပြောင်းလဲမှုများကို နောက် simulation step မှစ၍ လိုက်သွားပါတယ်။
- PID gain များနဲ့ motor force limit များသည် ဒီ MuJoCo နမူနာအတွက်သာဖြစ်ပြီး
  စက်ရုပ်အစစ်အတွက် တိုက်ရိုက်အသုံးပြုရန် မသတ်မှတ်ထားပါ။
- `max joint error` သည် joint target error များထဲမှ အကြီးဆုံးတန်ဖိုးကို radian ဖြင့်
  terminal မှာ တစ်စက္ကန့်တစ်ကြိမ် ပြပါတယ်။
- ဒီ script ကို `simulate` program အစား run ပါ။ Viewer ရဲ့ right-side control panel
  ကို ရည်ရွယ်ချက်ရှိရှိ ဖျောက်ထားပြီး Tkinter slider window က target များကို ထိန်းပါတယ်။
