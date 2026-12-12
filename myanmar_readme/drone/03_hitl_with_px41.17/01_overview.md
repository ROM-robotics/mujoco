# PX4 v1.17 HITL ခြုံငုံသုံးသပ်ချက်

## ရည်ရွယ်ချက်

ဒီသတ်မှတ်ချက်မှာ [MuJoCo box-frame drone](../box_frame_catchy_drone.xml)
ကို PX4 Autopilot **v1.17** နဲ့ hardware-in-the-loop ချိတ်ဆက်ရန်
အဆင့်အလိုက် ရည်ရွယ်ချက်ကို မှတ်တမ်းတင်ပါမယ်။

လက်ရှိ repo တွင် SITL/HITL bridge implementation မပါသေးသဖြင့်
အောက်ပါအဆင့်များက integration plan အဖြစ် သတ်မှတ်ပါ။

Python bridge သို့မဟုတ် MuJoCo script ကို run မည်ဆိုပါက repository root
(`mujoco/`) မှာ အောက်ပါအတိုင်း ROS 2 environment ကိုရှင်းပြီး project
`.venv` ကို activate လုပ်ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
```

## အခြေခံမူ

PX4 ၏ controller, estimator, mixer, commander, parameter system
တို့ကို ရပ်စရာမလိုဘဲ functional HITL stack အဖြစ်ထားပါ။
MuJoCo မှာတော့ physics, actuator thrust, sensor model ကို
simulation အဖြစ်ထားပါ။

```text
MuJoCo
  -> synthetic sensors
  -> HIL MAVLink adapter
  -> PX4 v1.17 firmware
  -> actuator/mixer outputs
  -> HIL MAVLink adapter
  -> MuJoCo actuator thrust
```

## PX4 v1.17 အတွက် ပြင်ဆင်ရမည့်အပိုင်းများ

1. PX4 v1.17 source ကို checkout/build လုပ်ပါ။
2. စက်ပစ္စည်းပေါ်မှာ SITL မဟုတ်ဘဲ HITL target အား PX4 ပုံမှန် HIL
   method ဖြင့်တပ်ဆင်ပါ။
3. PX4 ရဲ့ actuator/mixer configuration ကို လျော့ရဲဘေး
   ရှိမရှိ စစ်ဆေးပါ။
4. HIL sensor messages နှင့် actuator messages မှာ
   PX4 v1.17 တူညီသော message schema ကို သုံးပါ။
5. UDP/UART transport rate ကို real-time 50/100/250 Hz
   စမ်းသပ်အခြေအနေနဲ့ ချိန်ညှိပါ။
6. EKF2, magnetometer, GPS, airspeed, battery, barometer
   အထောက်အပံ့တစ်စိတ်တစ်ပိုင်းကို PX4 parameter အားမရိုသေ
   အောင်ချိန်သိမ်းပါ။

## Model သတ်မှတ်ချက်

လက်ရှိ MJCF model ထဲတွင် ၄-rotor actuator ပါဝင်သော်လည်း
controller က `xfrc_applied` ကိုသုံးထားသည်။ PX4 သုံးမယ်ဆိုရင်
အောက်ပါ အပြောင်းအလဲများ လိုအပ်ပါမယ်။

- Python feedback controller ကိုဖယ်ပါ။
- PX4 actuator normalized output ကို rotor thrust အဖြစ်ပြောင်းပါ။
- `gear="0 0 1 0 0 0"` ကို rotor-specific torque/thrust အတိုင်း
  mixer map ထည့်ပါ။
- Quad rotor order သို့မဟုတ် motor spin အရ yaw torque ကို
  သတ်မှတ်ပါ။
- Rotor thrust limit ကို XML `ctrlrange` နဲ့ကိုက်ညီအောင်ပြင်ပါ။
- Battery/mass/inertia/center-of-mass ကို physical build
  အတိုင်းပေါင်းစပ်ပါ။

## MAVLink integration

Bridge implementation မှ ပို့ရမယ့် sensor အချက်အလက်များ-

- Attitude quaternion
- Angular velocity
- Acceleration
- Barometric height
- GPS position/velocity
- Compass heading
- System/arming state

PX4မှ လက်ခံရမည့် actuator အချက်အလက်များ-

- normalized motor values
- armed/disarmed status
- output mask
- timestamp

## စမ်းသပ်စီစဉ်

### အဆင့် 1: Sensor loop

- PX4 EK2 estimate attitude/position ကို MuJoCo state နှင့် နှိုင်းပါ။
- GPS position offset၊ NED/ENU coordinate၊ yaw frame ကိုအရင်စစ်ပါ။

### အဆင့် 2: Mixer loop

- Motor 0 မှ 3 ကိုတစ်ခုချင်းစီ driveပြပြီး
  torque/thrust တန်ဖိုးကို MuJoCo model မှ ညီညာခြင်းကိုစစ်ပါ။

### အဆင့် 3: Stabilization

- throttle idle မှ armမလုပ်မီ low thrust/run-away prevention ထည့်ပါ။
- Roll/pitch/yaw attitude hold ကိုမြေပြင်အောက်မြင်ရအောင်စစ်ပါ။

### အဆင့် 4: Position/mission

- Takeoff, hold, move N/E/D, land, RTL scenario များကိုစမ်းပါ။
- Bridge latency နှင့် PX4 estimator lag ကို chart များဖြင့်ကြည့်ပါ။

## First implementation scope

အောင်မြင်ဖို့ first pass တွင် အောက်ပါအတိုင်းစတင်သင့်ပါတယ်။

```text
MuJoCo physics
  + one HIL bridge process
  + PX4 v1.17 HIL firmware
  + MAVLink/UDP or serial transport
  + QGroundControl
  + no automatic Python position controller
```

> **သတိပြုချက်:** PX4 v1.17 release/tag အမည်၊ board target၊
> HIL MAVLink message behavior တို့ကို ရေးမှတ်ထားသော firmware source
> နှင့် PX4 1.17 parameter များစစ်ပြီးမှ implementation
> အဆင့်ပြုလုပ်သင့်ပါတယ်။
