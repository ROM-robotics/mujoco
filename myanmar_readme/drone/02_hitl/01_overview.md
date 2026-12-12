# HITL ခြုံငုံသုံးသပ်ချက်

## ရည်ရွယ်ချက်

Hardware-In-the-Loop (HITL) ရည်ရွယ်ချက်မှာ physical flight
controller ကို သုံးပြီး MuJoCo physics/sensor simulation ကို
control loop နဲ့ ချိတ်ဆက်ခြင်းဖြစ်ပါမယ်။ SITL လောက် software
တစ်ခုထဲမလိုဘဲ hardware, interface နှင့် transport ကိုပါ
စမ်းသပ်နိုင်ပါတယ်။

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
MuJoCo physics
      |
      | simulated sensor data
      v
HIL MAVLink / Serial / UDP adapter
      |
      v
PX4 flight controller hardware
      |
      | actuator / PWM / ESC outputs
      v
HIL adapter
      |
      v
MuJoCo motor thrust application
```

## HITL မတိုင်မီ လိုအပ်ချက်များ

- Physical PX4-compatible flight controller။
- PX4 firmware တင်နိုင်သော host interface။
- USB/UART/Ethernet သို့မဟုတ် network HIL bridge။
- စကားရထားရစပ် yaw/pitch/roll frame တူညီမှု။
- Propeller မပါထားသော hardware လုံခြုံမှု mode။
- Ground station/QGroundControl အသုံးပြုမှု။

## အမျိုးအစားပြင်ဆင်ရန်

HITL bridge က အနည်းဆုံး အောက်ပါဆောက်ပုံနှစ်ခုကို ထောက်ပံ့သင့်ပါတယ်။

### 1. Sensor HIL

Flight controller ထံ simulated IMU, barometer, magnetometer,
GPS နှင့် attitude/position အချက်အလက်များကို ပို့ပါ။

### 2. Actuator HIL

Flight controller မှ motor/servo output ကို လက်ခံပြီး
normalized thrust အဖြစ် MuJoCo ရဲ့ actuator များကို
map ပြန်လုပ်ပါ။

## လုံခြုံရေးအတိုင်းအတာ

HITL ကို အကောင်းဆုံး လုပ်ထားတဲ့အတိုင်း—

- အစမ်းမှာ propeller မတပ်ပါနှင့်။
- ESC ကို arm မဖြစ်အောင် disable မှာ။
- QGroundControl ကို simulation mode ဖြင့် run ပါ။
- Physical motor နှင့် HIL actuator မှားချိတ်မိလျှင်
  emergency kill switch အသုံးပြုပါ။
- Firmware HIL configuration ပြန်ပြောင်းပြီးကို
  လက်ရှိ hardware setup ကို documentation လုပ်ပါ။

## SITL နှင့် HITL ကွာခြားချက်

| Topic | SITL | HITL |
|---|---|---|
| PX4 executable | PC process | Flight controller hardware |
| Sensor | Software-generated | Hardware/Firmware + HIL input |
| Motor | XML actuator | PX4 output + adapter |
| Hardware bus timing | မပါမလို | အရေးကြီး |
| လျင်မြန်စွာ ပြင်နိုင်မှု | မြင့် | ဆင်း |

> SITL နဲ့ PASS/Fail ဖြစ်သော test suite ကိုအရင်အောင်မြင်ပြီးမှ
> HITL သို့ ရွှေ့ရမယ်။ HITL တွင် transport, firmware parameter,
> sensor calibration များက အဓိက test ပြင်ဆင်ရမယ့် အပိုင်းဖြစ်ပါတယ်။

