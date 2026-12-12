# SITL ခြုံငုံသုံးသပ်ချက်

## ရည်ရွယ်ချက်

ဒီနေရာမှာ MuJoCo ကို Software-In-the-Loop (SITL) အဖြစ်
PX4 သွားနိုင်ဖို့ အကြမ်း လုပ်ငန်းစဉ်ကို ဖော်ပြပါမယ်။
SITL တွင် PX4 flight stack၊ simulator၊ ground station တို့အားလုံးကို
အဓိကအားဖြင့် PC ကနေ run ပါမယ်။ ရုပ်ပိုင်း flight controller သို့မဟုတ်
ရုပ်ပိုင်း motor မလိုအပ်ပါ။

Python bridge သို့မဟုတ် MuJoCo script ကို run မည်ဆိုပါက repository root
(`mujoco/`) မှာ အောက်ပါအတိုင်း ROS 2 environment ကိုရှင်းပြီး project
`.venv` ကို activate လုပ်ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
```

## အခြေခံစနစ်

```text
QGroundControl
      |
      | MAVLink
      v
PX4 SITL process
      |
      | HIL/actuator messages
      v
MuJoCo + Python bridge
      |
      v
Drone physics / sensors
```

## လုပ်ငန်းခွဲများ

1. PX4 SITL build ဖန်တီးခြင်း။
2. MuJoCo မှာ drone state ကို physics ဖြင့် တွက်ခြင်း။
3. Drone position၊ attitude၊ velocity၊ angular velocity၊
   GPS/barometer/IMU/compass အချက်အလက်များကို PX4 အတွက်
   sensor message အဖြစ်ပို့ခြင်း။
4. PX4 မှ actuator/motor output ကို သိမ်းပြီး MuJoCo rotor
   thrusts အဖြစ်ပြောင်းခြင်း။
5. MuJoCo frame ကို MAVLink timebase/north-east-down coordinate
   system အဖြစ်ပြောင်းခြင်း။
6. Arm၊ takeoff၊ position hold၊ land စသည့် mission များကို
   QGroundControl သို့မဟုတ် MAVLink client ဖြင့် စမ်းခြင်း။

## လက်ရှိ simulator မှ အသုံးပြုရန်

ရည်ရွယ်ချက်အပိုင်းအခြားကြောင့် လက်ရှိ
[box_frame_catchy_drone.py](../box_frame_catchy_drone.py) ကို
SITL bridge အဖြစ် အစားထိုးရပါမယ်။ အဲဒီ script ထဲရှိ
Python feedback controller ကို မသုံးတော့ဘဲ PX4 က motor
actuator result ကို authoritative controller အဖြစ်ထားပါ။

Script ကို အနည်းဆုံး ရေးရမည့် အပိုင်းများ-

- MuJoCo state reads။
- Sensor message conversion။
- PX4 actuator output reads။
- MuJoCo motor thrust conversion။
- UDP/TCP transport နှင့် timestamp စနစ်။
- Viewer rendering နှင့် simulation stepping။
- Emergency stop/reset/initial pose။

## Coordinate system

PX4 SITL နှင့် MuJoCo စနစ်များ ကွာနေလောက်ပါက
တော်တော်အားဖြင့် အောက်ပါ conversion လိုအပ်ပါတယ်။

| အချက် | MuJoCo | PX4/MAVLink |
|---|---|---|
| အမြင့် | Z ကို အပေါ် | NED အရ Z ကို အောက် |
| Horizontal frame | ရိုးရာ ENU သုံးနိုင် | PX4/NED သုံးရန် |
| Quaternion | MuJoCo xmat/qpos အခြေပြု | PX4 နဲ့ MAVLink ကိုက်ညီသော attitude |

Coordinate frame ကို simulator bridge အစမှာ unit test
ကြည့်ရမယ်။ Position `(x=1, y=0, z=1.8)` သို့မဟုတ်
roll/pitch 90-degree အနေအထားကိုသာမန်ာစစ်ပါ။

## SITL အောင်မြင်ကြောင်း စစ်ရန်

- PX4 မှ IMU sensor stream ရရှိခြင်း။
- MuJoCo ရဲ့ physical position ကို EKF estimate နဲ့ တူညီခြင်း။
- Motor output အားလုံး arm state အရ active/stop ဖြစ်ခြင်း။
- Height ကို PX4 output သို့မဟုတ် EKF estimate မှမြင်ရခြင်း။
- Position hold မှ drone မပြန်ကျသည့်အထိ test ပြုလုပ်နိုင်ခြင်း။
- Arm/disarm/land/reset scenario များကို ပြန်စတင်နိုင်ခြင်း။

> **ထိန်းသိမ်းရန်:** SITL က PX4 software logic ကို စမ်းသပ်နိုင်သော်လည်း
> စက်ပစ္စည်း communication, ESC timing, vibration, voltage sag
> တို့ကို အပြည့်အဝ မဖော်ပြနိုင်ပါ။

# Q1. ရည်ရွယ်ချက် ၃ ခု၏ ကွာခြားချက်

## 1. SITL ရည်ရွယ်ချက်

**Software-In-the-Loop** တွင် PX4 flight controller software ကို
real hardware မပါဘဲ computer ပေါ်တွင် run ပါမယ်။

ရည်ရွယ်ချက်များ-

- PX4 estimator၊ commander၊ controller နှင့် mixer များကို
  software အခြေအနေဖြင့် စမ်းသပ်ခြင်း။
- MuJoCo တွင် drone physics နှင့် sensor data ထုတ်ခြင်း။
- PX4 output မှ motor thrust သို့ပြောင်းခြင်း။
- Real flight မမတိုင်မီ arm၊ takeoff၊ hover၊ landing ကဲ့သို့
  အခြေခံအခြေအနေများကို စမ်းသပ်ခြင်း။

SITL တွင် **PX4 software logic** ကို အဓိကစမ်းသပ်သည်။

## 2. HITL ရည်ရွယ်ချက်

**Hardware-In-the-Loop** တွင် physical flight controller board ကို
အသုံးပြုပြီး MuJoCo မှ physics/sensor simulation နှင့် ချိတ်ဆက်သည်။

ရည်ရွယ်ချက်များ-

- Real flight controller hardware၊ firmware၊ clock နှင့်
  UART/USB/network transport များကို စမ်းသပ်ခြင်း။
- PX4 actuator/PWM/motor output များကို MuJoCo တွင် thrust အဖြစ်ရယူခြင်း။
- MuJoCo ရဲ့ IMU၊ GPS၊ barometer၊ magnetometer sensor data များကို
  flight controller သို့ပို့ခြင်း။
- Hardware communication latency၊ sensor timing နှင့်
  firmware behavior ကို စစ်ဆေးခြင်း။

HITL တွင် **PX4 software နှင့် physical interface နှစ်ခုလုံး** ကိုစမ်းသည်။

## 3. PX4 v1.17 HITL ရည်ရွယ်ချက်

အပေါ် HITL ရည်ရွယ်ချက်ကို အထူးသက်ဆိုင် PX4 Autopilot
**version 1.17** နှင့် ပြန်လည်ချိန်ညှိထားခြင်းဖြစ်သည်။

ရည်ရွယ်ချက်များ-

- PX4 v1.17 firmware သတ်မှတ်ချက်နှင့် HIL/actuator
  message format ကို အသုံးပြုခြင်း။
- PX4 v1.17 mixer၊ estimator၊ commander နှင့် control loop များကို
  MuJoCo model အဖြစ် စမ်းသပ်ခြင်း။
- PX4 v1.17 sensor၊ coordinate conversion နှင့် actuator output
  များကို စူးစမ်းခြင်း။
- Real flight မစမီ PX4 1.17 ကို HITL လုံလုံခြုံခြုံ စစ်ဆေးခြင်း။

ဒါဟာ **PX4 v1.17 သီးသန့် hardware-in-the-loop integration ပရောဂျက်**
ဖြစ်သည်။

## အကျဉ်းချုပ်

| ရည်ရွယ်ချက် | စမ်းသပ်သည့်အရာ |
|---|---|
| SITL | PX4 software flight stack + simulated physics |
| HITL | Physical flight controller + simulated physics |
| PX4 v1.17 HITL | Physical PX4 v1.17 firmware + hardware interface + MuJoCo physics |

အကြမ်းအားဖြင့်-

```text
SITL = Software-only testing
HITL = Hardware firmware + simulation testing
PX4 1.17 HITL = Version-specific HITL testing
```

