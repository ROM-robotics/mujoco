# Q1: MuJoCo ENU နှင့် PX4 NED ကြား Coordinate Conversion

## အဖြေ

လိုအပ်သည်။ MuJoCo မှ PX4/SITL သို့ sensor state ပို့ရာတွင်
**ENU → NED** conversion လိုသည်။ PX4 မှ MuJoCo သို့ actuator သို့မဟုတ်
position command ပြန်ထည့်ရာတွင် **NED → ENU** conversion လိုသည်။

MuJoCo သည် မူလ coordinate frame ကို အတင်း သတ်မှတ်ထားခြင်းမဟုတ်သဖြင့်
အောက်တွင် သတ်မှတ်ထားသည်ကို အောက်ပါအတိုင်းယူထားသည်။

- MuJoCo world frame = ENU
- East = X
- North = Y
- Up = Z
- PX4 world frame = NED
- North = X
- East = Y
- Down = Z

## Position conversion

ENU မှ NED:

```text
east  = enu.x
north = enu.y
up    = enu.z

ned.x = north
ned.y = east
ned.z = -up
```

NED မှ ENU:

```text
enu.x = ned.y
enu.y = ned.x
enu.z = -ned.z
```

Python တွင် ပြုလုပ်နိုင်သော conversion:

```python
def enu_to_ned(position_enu):
    x, y, z = position_enu
    return (y, x, -z)


def ned_to_enu(position_ned):
    x, y, z = position_ned
    return (y, x, -z)
```

ဥပမာ:

```text
ENU (x=1, y=2, z=1.8)
-> NED (north=2, east=1, down=-1.8)
```

MuJoCo XML အတွင်း X/North၊ Y/East စနစ်ကို သုံးထားပါက
position mapping ကို အောက်ပါအတိုင်း ပြောင်းပေးရမည်။

```text
NED = (MuJoCo X, MuJoCo Y, -MuJoCo Z)
```

ဒါကို code အစမှာ unit test တစ်ခုဖြင့် အတည်ပြုရမည်။

## Velocity conversion

Position နှင့်နည်းတူ velocity ကိုလည်း သီးခြား conversion လုပ်ရမည်။

```python
enu_velocity = (
    data.qvel[0],
    data.qvel[1],
    data.qvel[2],
)
ned_velocity = enu_to_ned(enu_velocity)
```

Angular velocity အတွက်လည်း world-frame component များနှင့်
body-frame component များသည် coordinate conversion အတူတူ
လုပ်သင့်သည်ဟု ထင်မှတ်မထားရ။ World-frame quaternion များကို
rotation မှ ဖြတ်ပြီး MuJoCo FLU body frame နှင့် PX4 FRD body frame
ကြားတစ်ဖက်စီကိုလည်း စမ်းသပ်ရမည်။

## Quaternion/Attitude conversion

Position conversion အတွက်သာ [NED = (north, east, -down)] ကို
မသုံးရ။ Rotation တစ်ခုကို coordinate frame အလိုက်
ပြောင်းရာတွင် attitude quaternion ကို သီးခြားဟန်ဖြင့်
စီစဉ်ရမည်။

တစ်ဖက် conversion များအနေနှင့် အောက်ပါ transformation ကို
အခြေခံနိုင်သည်။

```text
C_ENU_TO_NED =
[
    [0, 1, 0],
    [1, 0, 0],
    [0, 0, -1],
]
```

```text
C_NED_TO_ENU = C_ENU_TO_NED
```

ဒါသည် ENU/NED vector ပြောင်းနည်းဖြစ်ပြီး attitude conversion
quaternion ကို C matrix တိုက်ရိုက်မဖြစ်သေးပါ။

Quaternion များတွင် convention များကို အောက်ပါအတိုင်း ထိန်းရမည်။

- MuJoCo quaternion format = `(w, x, y, z)`
- MAVLink/PX4 quaternion ကိုလည်း အပြင် interface အရ
  `w, x, y, z` ဖြင့် mapping လုပ်ပြီး unit test ပြုလုပ်ရမည်။
- MuJoCo active rotation နဲ့ passive frame rotation တစ်ခုကို
  မရောထွေးရ။

## Unit tests

အနည်းဆုံး test cases:

```python
assert enu_to_ned((1.0, 2.0, 1.8)) == (2.0, 1.0, -1.8)
assert ned_to_enu((2.0, 1.0, -1.8)) == (1.0, 2.0, 1.8)

assert enu_to_ned((0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)

# ENU NED round-trip
enu = (1.0, -2.0, 3.5)
assert ned_to_enu(enu_to_ned(enu)) == enu
```

## အနှစ်ချုပ်

- `ENU -> NED`: `(E, N, U) -> (N, E, -U)`
- `NED -> ENU`: `(N, E, D) -> (E, N, -D)`
- Position နှင့် velocity နှစ်ဖက်စလုံး conversion လုပ်ရမည်။
- Quaternion ကို သိမ်းသည့် format နှင့် frame convention ကို
  MuJoCo/PX4 လက်ကျကျ စစ်ဆေးပြီး သီးခြား unit test လုပ်ရမည်။

# Q2: Timestamp နှင့် Time Frame Conversion

## အဖြေ

Time value များကို coordinate frame အဖြစ် conversion မလုပ်ရပေမည်။
သို့သော် unit နှင့် time origin/timebase ကို တူညီအောင်
ပြောင်းပေးရမည်။ မူလအားဖြင့် SITL bridge တွင်
**MuJoCo simulation time** ကို **PX4/MAVLink timestamp** အဖြစ်
mapping လုပ်ရမည်။

## အဓိက timebases

| စနစ် | မူလ unit/timebase |
|---|---|
| MuJoCo `data.time` | seconds from simulation start |
| Python `time.monotonic()` | platform monotonic seconds |
| Python `time.time()` | Unix epoch seconds |
| MAVLink `time_usec` | microseconds |
| PX4 SITL | PX4 boot/monotonic or MAVLink epoch convention၊ message အလိုက် ကွဲနိုင် |

မူလ MuJoCo `data.time` သည် Unix epoch timestamp မဟုတ်ပါ။
ဒါကြောင့် `data.time` ကို Unix timestamp အဖြစ် တိုက်ရိုက်သတ်မှတ်၍
မပို့ရပါ။

## Time conversion

MuJoCo seconds မှ MAVLink microseconds:

```python
def seconds_to_mavlink_usec(seconds):
    return int(seconds * 1_000_000)
```

MAVLink microseconds မှ seconds:

```python
def mavlink_usec_to_seconds(time_usec):
    return time_usec / 1_000_000
```

SITL bridge ရဲ့ base time ကို သတ်မှတ်ပါ။

```python
SITL_TIME_OFFSET_USEC = 0


def mj_to_px4_time_usec(mj_time_seconds):
    return SITL_TIME_OFFSET_USEC + seconds_to_mavlink_usec(mj_time_seconds)
```

Time offset သည် PX4 sensor message ၏
`time_usec` ထည့်ရေးထားသည့် သတ်မှတ်ချက်ကိုလိုက်ရန်
run-start context တွင် တစ်ခါသာ set ရမည်။

## MAVLink Sensor Messages

MuJoCo state ပေးသော sensor messages တွင်
`time_usec` ကို simulation elapsed time မှ စတင်ပြီး
microseconds သို့ပြောင်းရမည်။

```python
sensor_time_usec = seconds_to_mavlink_usec(data.time)
```

`HIL_ACTUATOR_CONTROLS.time_usec` အတွက်လည်း message သတ်မှတ်ချက်နှင့်
PX4/MAVLink contract ကိုလိုက်ပြီး bridge-local timestamp ထည့်ရမည်။
Sensor/actuator timestamp များကို 서로 တူရန်
တစ်ချက်အဆုံး `data.time` အပေါ်မှ derive ရမည်။

## Wall-clock နှင့် Simulation clock

Simulation နှင့် real-time မတူလျှင် အောက်ပါစနစ် ၃ ခုရှိသည်။

1. **Real-time simulation**
   - MuJoCo step တစ်ခုကို timestep အတိုင်း sleep လုပ်ခြင်း။
   - Timestamp နှင့် physics time ကို ကောင်းစွာခြင်း။
   - PX4 ၏ real-time scheduling နဲ့တူသည်။

2. **Paused/faster-than-real-time**
   - `data.time` သည် PX4 wall-clock ထက်ရှေ့သို့မဟုတ်
     နောက်ကျနိုင်သည်။
   - PX4 timeout/watchdog နှင့် estimator behavior မဖြစ်မနေလိုက်ဖို့
     စစ်ရမည်။

3. **Wall-clock binding**
   - Timestamp ကို `time.time_ns() // 1_000` သို့မဟုတ်
     monotonic origin အခြေခံထားသော PX4 timestamp ပြောင်းနိုင်သည်။
   - သို့သော် MuJoCo physics နှင့် wall-clock မတူပါက
     frame synchronization ကိုမူတည်ရမည်။

## Rollback / Wraparound / Precision

- Timestamp မတူသွားနေလျှင် monotonic စစ်ဆေးပါ။
- Sensor value အတန်းတန်းကြား timestamp ကို
  simulation timestep များဖြင့် တိုးပေးပါ။
- Large float seconds ကို μs integer သို့ပြောင်းရာတွင်
  round-off ဖြစ်နိုင်သည်။ long-running run များတွင်
  elapsed-time ကို microseconds အဖြစ် accumulate လုပ်ရန်
  `int(data.time * 1e6)` ထက်တိကျစီမံပါ။
- MAVLink 32/64-bit field အမျိုးအစားနှင့် wraparound ကို
  ပါ၀င်သည့် message schema အရ စစ်ရမည်။
- System clock ပြန်ပြင်ခြင်း၊ suspend/hibernate သို့မဟုတ်
  wall-clock jump များကို estimator အတွက် မလိုအပ်သလို
  monotonic clock ကိုထိန်းသိမ်းထားရမည်။

## Synchronization Test

အနည်းဆုံး unit test များ-

```python
assert seconds_to_mavlink_usec(1.5) == 1_500_000
assert mavlink_usec_to_seconds(1_500_000) == 1.5
assert mj_to_px4_time_usec(0.002) == 2_000

# Round-trip elapsed-time test
elapsed_time = 123.456789
time_usec = seconds_to_mavlink_usec(elapsed_time)
assert abs(mavlink_usec_to_seconds(time_usec) - elapsed_time) < 1e-6

# Deterministic timebase test
assert seconds_to_mavlink_usec(0.002) == 2_000
assert seconds_to_mavlink_usec(0.004) > seconds_to_mavlink_usec(0.002)
```

Runtime ထိန်းသိမ်းမှုအတွက်:

```text
1. MuJoCo data.time = 0.002
2. MAVLink time_usec = 2,000
3. PX4 received timestamp >= previous timestamp
4. Difference = exactly simulation step where possible
5. Sensor and actuator timestamps စနစ်တစ်ခုတည်းကိုသုံးခြင်း
```

## အနှစ်ချုပ်

- Timestamp conversion ဟုဆိုရာတွင်
  ENU/NED အတွက် frame conversion မဟုတ်ဘဲ
  **seconds → microseconds** နှင့် **origin/timebase alignment** ဖြစ်သည်။
- MuJoCo `data.time` ကို Unix/MAVLink absolute epoch အဖြစ်
  တိုက်ရိုက်သတ်မှတ်မထားရ။
- Bridge တစ်ခုချင်းကို simulation elapsed time သို့မဟုတ်
  monotonic PX4 timebase တစ်ခုကို မူတည်ပြီး mapping လုပ်ရမည်။
- Sensor၊ estimator၊ actuator နှင့် viewer အတွင်း
  တစ်ခုတည်းသော time origin ကိုရည်ညွှန်းရမည်။

# Q3: MuJoCo နှင့် PX4 SITL အတွက် အခြားလိုအပ်နိုင်သော Conversion များ

## 1. အမြန်အနှစ်ချုပ်

Coordinate conversion နှင့် timestamp/units conversion များအပြင်
အောက်ပါအချက်များကို လိုအပ်နိုင်သည်။

| အမျိုးအစား | MuJoCo | PX4/SITL |
|---|---|---|
| World position | ENU, metres | NED, metres |
| World velocity | ENU, m/s | NED, m/s |
| Body attitude | quaternion/rotation matrix, MuJoCo frame | PX4 quaternion/NED-FRD attitude |
| Body angular velocity | MuJoCo body convention, rad/s | FRD, rad/s |
| Acceleration | MuJoCo axis convention, m/s² | PX4 IMU/FRD, m/s² |
| Motor actuator | normalized value သို့မဟုတ် torque/thrust | normalized actuator/mixer output |
| GPS | world position/lat-lon conversion | lat/lon/altitude |
| Barometer | height/pressure conversion | altitude/pressure Pa |
| Magnetometer | magnetic vector body frame | PX4 magnetometer body axis |

## 2. Position ကို NED/ENU ပြောင်းပြီးချိန်ညှိခြင်း

```python
def enu_to_ned(position_enu):
    x, y, z = position_enu
    return (y, x, -z)


def ned_to_enu(position_ned):
    x, y, z = position_ned
    return (y, x, -z)
```

Position မှာ frame + unit ကို တစ်ပြိုင်တည်းစစ်ရမည်။
MuJoCo မှ metre၊ PX4 မှလည်း metre ဖြစ်သော်လည်း
pixel, centimeter, millimeter အသုံးပြုသည့် payload များတွင်
ကိုယ်တိုင်ပြောင်းရမည်။

## 3. GPS/Local Position Conversion

PX4 ကို fixed global position simulator မှပို့နိုင်ရန်
local position ကို lat/lon/height သို့ပြောင်းရမည်။

```text
Local offset north/east = NED local position
Latitude = base_latitude + north / EarthRadius
Longitude = base_longitude + east / (EarthRadius * cos(base_latitude))
Altitude = base_altitude - down
```

မြေပြင်ရိပ်ရာအနည်းအကွာမှသာ planar approximation ကို
အသုံးပြုသင့်သည်။ မြောက်လတ္တီတွဒ်အနီး၊ ရရှိရာအကွာဝေးကြီး
သို့မဟုတ် တကွပ်ကွပ်စစ်မှုလိုသည်ဆိုပါက geodetic/ECEF
library သို့ပြောင်းသင့်သည်။

## 4. Attitude/Quaternion

MuJoCo quaternion `(w, x, y, z)` ဖြစ်သည်။
PX4/MAVLink ကိုလည်း quaternion convention များကို အတိအကျစစ်ရမည်။
Rotation axes၊ frame handedness နှင့် body frame ကိုမရောထွေးရ။

Attitude conversion tests:

```text
Identity attitude -> roll=pitch=yaw=0
90-degree yaw -> correct heading sign
Positive pitch -> expected sign on MuJoCo/PX4
Positive roll -> expected sign on MuJoCo/PX4
```

Quaternion ကို `qpos[3:7]` ထဲမှရယူပြီး normalized ဖြစ်ကြောင်း
check လုပ်နိုင်သည်။

```python
import numpy as np

q = np.array(data.qpos[3:7], dtype=np.float64)
q /= np.linalg.norm(q)
```

Quaternion singularities မရှိသော်လည်း Euler angles ကို
ပြောင်းရာတွင် gimbal-lock မဖြစ်အောင် wrapper function
အရေတွက်စစ်ရမည်။

## 5. Linear Acceleration

IMU acceleration သည် gravity ပါဝင်/မပါဝင်ကို သီးခြားခွဲသိရမည်။

- MuJoCo body proper acceleration မှ gravity term ကို ရယူနိုင်သည်။
- PX4 IMU သည် accelerometer specific force အဖြစ်ရှိနိုင်သည်။
- မှန်ကန်သော body-frame axis, sign နှင့် gravity ကိုစစ်ရမည်။

```text
accelerometer_body = MuJoCo body-frame acceleration - gravity_body
```

Specific force နှင့် linear acceleration အသုံးပြုခြင်းနှစ်မျိုးကို
တမူတူ အသုံးမပြုရ။

## 6. Angular Velocity

MuJoCo နှင့် PX4/Gyro အခိုင်အမာ axes မတူနိုင်သည်။

```python
def enu_vector_to_ned(vector_enu):
    x, y, z = vector_enu
    return (y, x, -z)
```

World-frame angular velocity အတွက်အထက် function တစ်ခုလုံး
မသုံးရ။ MuJoCo `data.qvel[3:6]` သည် free joint convention များကို
စစ်ပြီး body/world reference ကိုသေချာပြောင်းရမည်။

Unit = rad/s။ PX4 မှ rpm သို့မဟုတ် degree/s ပေးလျှင်
မလိုအပ်သော unit ကိုမူတည်ပြောင်းရမည်။

```python
import math

rad_to_deg = 180.0 / math.pi
deg_to_rad = math.pi / 180.0
rpm_to_rad_per_s = 2.0 * math.pi / 60.0
```

## 7. Force/Torque Conversions

Rotor thrust များကို coordinate frame ပြောင်းပါ။

- MuJoCo actuator force = Newton
- Rotor thrust axis = MuJoCo z-axis သို့မဟုတ် custom XML axis
- PX4 actuator output = normalized [0,1] သို့မဟုတ် [-1,1]
- PX4 mixer output ကို rotor thrust/torque အဖြစ်ပြောင်းရမည်။

```text
MuJoCo ctrl = actuator_range_map(PX4 normalized output)
thrust_N = actuator_gain * normalized_output
Yaw torque = sum(yaw_sign[i] * torque[i])
```

Rotor actuator axis ကို XML ကြည့်၍
body-frame torque sign နှင့် thrust direction ကိုစစ်ရမည်။
Negative thrust သို့မဟုတ် unidirectional motor output များကို
safe-clamp လုပ်ရမည်။

## 8. Sensor Conversions

### IMU Accelerometer

- Output unit = m/s²
- Body frame = PX4 FRD/NED
- Gravity bias ကို handle လုပ်ရမည်။

### IMU Gyroscope

- Output unit = rad/s
- Body-frame orientation = right-hand rotation
- Noise/bias/drift ကို optional SITL sensor model ထဲထည့်နိုင်သည်။

### Magnetometer

- Magnetic field vector ကို body frame သို့ rotate ပြောင်းရမည်။
- East/north/down သို့မဟုတ် sensor body axes ကိုလိုက်ရမည်။
- Unit = microtesla သို့မဟုတ် normalized field vector၊
  PX4 message contract ကိုလိုက်ရမည်။

### Barometer

- Pressure, height နှင့် temperature conversion ကို
  လေထု model စနစ်အပေါ်မူတည်ရမည်။

```text
pressure_Pa = sea_level_pressure * (1 - altitude_m / 44330)^5.255
altitude_m = 44330 * (1 - (pressure_Pa / sea_level_pressure)^0.1903)
```

အထက် approximation ကို sea-level/temperature/density
အခြေအနေကိုထည့်မဲ့ PX4 sensor model တွင်ပြောင်းနိုင်သည်။

### GPS

- MuJoCo local NED/ECEF ကို geodetic lat/lon/alt သို့ပြောင်းရမည်။
- Longitude cos(latitude)၊ Earth radius၊ ellipsoid datum ကို
  သေချာရမည်။
- GPS noise/lock/dropout ကို optional simulation မှထည့်နိုင်သည်။

## 9. Unit Conversion

လက်တွေ့အတော်များ၌အောက်ပါ units များကိုပြောင်းလဲနိုင်သည်။

```text
metres <-> centimetres/mm
m/s <-> cm/s
rad/s <-> deg/s
radian <-> degree
N <-> lbf/kgf
Pa <-> hPa
microtesla <-> tesla
RPM <-> rad/s
seconds <-> milliseconds/microseconds
```

## 10. Actuator/Control Signal Conversion

PX4 normalized motor output ကို MuJoCo actuator range သို့
linear mapping လုပ်ရမည်။

```python
def map_normalized(value, lower, upper):
    value = max(0.0, min(1.0, value))
    return lower + value * (upper - lower)
```

PX4 arm/disarm သဘောကို MuJoCo actuator state ဖြင့်ပြန်စစ်ရမည်။

```text
if disarmed:
    ctrl[:] = 0
elif armed:
    ctrl[:] = map_normalized(PX4_output, 0, actuator_range)
```

Throttle/motor index များကို rotor geometry အရ
MuJoCo XML actuator အတိုင်း map ရမည်။

## 11. အလိုအပ်ဆုံး Unit Test များ

```text
Identity attitude
90-degree pitch/roll/yaw
ENU/NED round-trip
World/body angular velocity sign
Positive Z up to positive altitude
PX4 output 0 -> MuJoCo ctrl 0
PX4 output 1 -> MuJoCo maximum thrust
PX4 disarmed -> MuJoCo all rotor control 0
GPS origin -> same local latitude/longitude/altitude
Timestamp monotonic increase
Thrust to force/torque sign test
```

## 12. အနှစ်ချုပ်

Q1, Q2 အပြင် MuJoCo/PX4 SITL bridge တွင်
ကိုက်ညီရမည့် conversion များမှာ-

- ENU/NED position and velocity
- NED-FRD attitude and body angular velocity
- IMU acceleration/angular velocity units
- Gravity and accelerometer bias convention
- GPS/lat/lon/altitude/local position
- Pressure/altitude/barometer
- Magnetometer frame and units
- Motor normalized output/thrust/torque
- Actuator and rotor yaw sign
- Seconds/milliseconds/microseconds/RPM/radians/degrees
- PX4 arm/disarm safety mapping

Q1/Q2/Q3 က တစ်ဆက်တည်း ဖြစ်သည်။
Frame conversion သာမလုပ်ပါက coordinate, sensor, control
အားလုံးအတွက် ပြန်လည်ညွှန်းရသော bug ဖြစ်နိုင်သည်။

# Q4: Module Refactor နှင့် Implementation အစီအစဉ်

## ကိုယ်တိုင်အကြံပြုချက်

ဟုတ်ပါတယ်။ Module နှစ်ခုစပြီး ရေးရန် အဆင့်ကောင်းသည်။
သို့သော် 2 ခုတည်းဖြင့်မရပ်သင့်ပါ။ Pure conversion logic ကို
coordinate-independent module ခွဲပြီး MuJoCo/PX4 များကို
သက်ဆိုင်သော adapter module ဖြင့် ချိတ်ရမည်။

အကြံပြု module စနစ်-

```text
frame_conversion.py
  - ENU/NED
  - position/velocity/vector
  - quaternion/rotation helpers
  - unit conversion
  - timestamp conversion

mujoco_px4_conversion.py
  - MuJoCo MjData/MjModel access
  - MuJoCo state extraction
  - PX4 sensor payload conversion
  - PX4 actuator payload conversion
  - frame_conversion.py calls

sitl_bridge.py
  - UDP/MAVLink transport
  - connection lifecycle
  - arm/disarm/reset
  - stepping/synchronization
```

အခြား module များသည်ဖြစ်နိုင်သည်။

```text
test_frame_conversion.py
test_mujoco_px4_conversion.py
test_sitl_bridge.py
```

## 1. frame_conversion.py

ပထမ module မှာ library dependency နည်းသင့်သည်။
Python standard library နှင့် NumPy သာသုံးသင့်သည်။
MuJoCo import ကို မထည့်ရ။
မဖြစ်မနေ PyMAVLink/MAVLink import ကိုလည်း မထည့်သင့်ပါ။

```python
import math
import numpy as np


ENU_TO_NED = np.array([
    [0.0, 1.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 0.0, -1.0],
], dtype=np.float64)


def enu_to_ned(vector_enu):
    return ENU_TO_NED @ np.asarray(vector_enu, dtype=np.float64)


def ned_to_enu(vector_ned):
    return ENU_TO_NED @ np.asarray(vector_ned, dtype=np.float64)


def seconds_to_usec(seconds):
    return int(seconds * 1_000_000)


def usec_to_seconds(time_usec):
    return time_usec / 1_000_000


def degrees_to_radians(degrees):
    return degrees * math.pi / 180.0


def radians_to_degrees(radians):
    return radians * 180.0 / math.pi


def rpm_to_rad_per_sec(rpm):
    return rpm * 2.0 * math.pi / 60.0


def rad_per_sec_to_rpm(rad_per_sec):
    return rad_per_sec * 60.0 / (2.0 * math.pi)
```

NED/ENU matrix ကို symmetric ဖြစ်၍ inverse ကို
အကျိုးတူ ပြုလုပ်နိုင်သည်။ Python တွင် `NED_TO_ENU`
name ကိုခွဲပြီး readability ကိုတိုးနိုင်သည်။

```python
NED_TO_ENU = ENU_TO_NED
```

## 2. frame_conversion.py ဖြင့် တာ၀န်များ

Q1 ကနေ Q3 အထိ ပါဝင်နိုင်သည့် pure helper များ-

- `enu_to_ned`, `ned_to_enu`
- `normalize_quaternion`
- `mujoquaternion_to_rotation_matrix`
- `rotation_matrix_to_mavlink_quaternion`
- `euler_to_rotation_matrix`
- `imu_acceleration`
- `imu_angular_velocity`
- `gps_to_geodetic`
- `geodetic_to_local_ned`
- `pressure_to_altitude`
- `altitude_to_pressure`
- `normalized_to_actuator`
- `actuator_to_normalized`
- `seconds_to_usec`, `usec_to_seconds`
- unit conversion helpers

Attitude quaternion conversion များကို
frame_conversion.py ထဲသို့မထည့်ခင်
right-hand coordinate convention နှင့် active/passive
rotation ကို unit test ဖြင့်သတ်မှတ်ရမည်။

## 3. mujoco_px4_conversion.py

ဒီ module က MuJoCo `MjModel`, `MjData` နှင့်
PX4 payload shapes ကိုသာသိသင့်သည်။

```python
import numpy as np
import mujoco

from frame_conversion import (
    enu_to_ned,
    seconds_to_usec,
)


def read_drone_position(data):
    return np.asarray(data.qpos[0:3], dtype=np.float64)


def read_drone_quaternion(data):
    return np.asarray(data.xquat if hasattr(data, "xquat")
                      else data.qpos[3:7],
                      dtype=np.float64)


def get_px4_position_ned(data):
    return enu_to_ned(read_drone_position(data))


def get_px4_timestamp_usec(data):
    return seconds_to_usec(data.time)
```

`free joint` ဖြစ်သည့် `capture_drone` ကို
body names/body IDs အနေဖြင့် ထုတ်ယူရမည်။
Index hard-code မလုပ်သင့်ပါ။

```python
def get_free_joint_position(model, data, body_name):
    body_id = mujoco.mj_name2id(
        model,
        mujoco.mjtObj.mjOBJ_BODY,
        body_name,
    )
    return data.xpos[body_id].copy()
```

## 4. Frame/Module Boundary

```text
sensors and IMUs
  -> mujoco_px4_conversion.py
  -> frame_conversion.py
  -> PX4 MAVLink/HIL payload

PX4 MAVLink actuator/HIL payload
  -> mujoco_px4_conversion.py
  -> actuator mapping
  -> MuJoCo data.ctrl
```

Conversion module နှစ်ခုကသေးသေးချင်းသေချာသင့်သည်။
Transport၊ networking၊ MAVLink connection ကို
လက်ရှိ module နှစ်ခုအတွင်းမထည့်ပါ။

## 5. Recommended Implementation Order

1. `frame_conversion.py` သုံးတာကိုစပါ။
   - ENU/NED vector
   - unit conversion
   - timestamp conversion

2. `test_frame_conversion.py` တွင် basic test များရေးပါ။
   - origin
   - basis vectors
   - round trip
   - positive Z/negative D
   - 90-degree yaw/roll/pitch
   - timestamp monotonic

3. `mujoco_px4_conversion.py` တွင် MuJoCo state extraction ရေးပါ။
   - body position
   - quaternion
   - velocity
   - IMU data

4. Actuator mapping ရေးပါ။
   - normalized PX4 output
   - MuJoCo actuator range
   - rotor index
   - arm/disarm/zero thrust

5. Sensor payload unit tests ရေးပါ။
   - zero attitude
   - 1 metre north/east/down
   - 90-degree attitude
   - timestamp

6. နောက်ဆုံးတွင် `sitl_bridge.py` / HIL transport ထည့်ပါ။

## 6. API Design

String suffix များကို function အမည်ထဲထည့်ပါ။

```text
position_enu_m
position_ned_m
velocity_enu_mps
velocity_ned_mps
angular_velocity_frd_radps
timestamp_usec
actuator_normalized
thrust_n
```

Function result အမည်ကိုနာမည်တပ်ခြင်းသည် frame, unit
နှင့် axis မတိတိသိနိုင်မှုကိုလျော့စေသည်။

ဥပမာ:

```python
def enu_to_ned(position_enu_m):
    ...
```

## 7. Refactor မလုပ်သင့်သောအပိုင်းများ

- MAVLink import ကို pure frame module ထဲမထည့်ပါ။
- MuJoCo import ကို pure frame module ထဲမထည့်ပါ။
- XML-specific body/actuator index ကို pure conversion သတ်မှတ်မထားပါ။
- HIL transport ကို unit conversion module ထဲမထည့်ပါ။
- Silent frame assumption မထားပါ။ Function အမည်သည်
  input/output frame ကိုပေါ်လွှမ်းဖော်ထားရမည်။
- Arbitrary magic numbers မသုံးပါ။

## 8. Unit Test မဖြစ်မနေရေးရမည့် စမ်းသပ်မှုများ

```text
ENU origin -> NED origin
ENU (1,2,3) -> NED (2,1,-3)
NED -> ENU round trip
Identity quaternion
Zero timestamp
Seconds -> microseconds
Microseconds -> seconds
RPM -> rad/s
Arm/disarm actuator
Disarmed all actuator controls equal 0
Mutually distinct rotor mappings
GPS origin local position
Barometric height round trip
```

## 9. MuJoCo data extraction ကို မင်းထင်ထားသည့်အတိုင်းစရမလား

အကျဉ်းအဖြေ- **ဟုတ်ပါတယ်။**

သင့်အကြံ `(1) frame_conversion.py`, `(2) mujoco_px4_conversion.py`
သည် refactor အတွက် အခြေခံကောင်းပါတယ်။ တင်သာ
`frame_conversion.py` ကို pure unit/frame module အဖြစ်၊
`mujoco_px4_conversion.py` ကို MuJoCo/PX4 adapter အဖြစ်
ခွဲထားသင့်သည်။

Code အဆင့်ကို-

```text
Pure conversion -> MuJoCo/PX4 adapter -> SITL transport
```

အဖြစ် ဖွဲ့ရမည်။ ဒါမှ Q1/Q2/Q3 မှာရေးထားသည့်
frame, units, timestamp, attitude, sensor, actuator
conversion များကို independent unit test လုပ်နိုင်ပြီး
နောင် PX4 1.17/HITL adapter ပြောင်းသည့်အခါ
core frame logic ကိုပြန်မရေးနိုင်ပါ။

# Q5: လက်ရှိ Implementation Progress

```text
Pure conversion -> MuJoCo/PX4 adapter -> SITL transport
```

အထက် architecture အားဖြင့် လက်ရှိ
**Pure conversion** နှင့် **MuJoCo/PX4 adapter** အဆင့်အချို့ကို
ပြီးပြီဖြစ်ပြီး **SITL transport** အဆင့်ကို မပြီးသေးပါ။

## 1. Pure conversion — ပြီးပါပြီ

[frame_conversion.py](/home/mr_robot/Desktop/Git/mujoco/myanmar_readme/drone/01_sitl/scripts/frame_conversion.py)
တွင် အောက်ပါ pure conversion များပါဝင်သည်။

- ENU/NED vector conversion
- Quaternion normalization
- Quaternion multiplication
- Quaternion/rotation matrix conversion
- Seconds/microseconds conversion
- Degrees/radians conversion
- RPM/rad-per-second conversion
- Barometric pressure/altitude formula
- Actuator normalized/range mapping

Pure conversion module က MuJoCo သို့မဟုတ် MAVLink library မသုံးဘဲ
independent unit test များဖြင့် စစ်နိုင်ပါပြီ။

## 2. MuJoCo/PX4 adapter — အခြေခံအဆင့် ပြီးပြီ

[mujoco_px4_conversion.py](/home/mr_robot/Desktop/Git/mujoco/myanmar_readme/drone/01_sitl/scripts/mujoco_px4_conversion.py)
တွင် အောက်ပါ adapter များရှိသည်။

- MuJoCo free joint position extraction
- MuJoCo linear velocity extraction
- MuJoCo body quaternion extraction
- MuJoCo angular velocity extraction
- MuJoCo simulation timestamp conversion
- MuJoCo ENU state ကို NED conversion
- PX4 normalized motor output ကို MuJoCo actuator range သို့ mapping
- Arm/disarm အခြေအနေအရ rotor actuator အားလုံးကို zero setting

သို့သော် adapter ကို အပြည့်အဝ complete မဟုတ်သေးပါ။

မပြီးသေးသော အပိုင်းများ-

- PX4 HIL actuator payload parsing
- MuJoCo IMU sensor payload ထုတ်ခြင်း
- GPS sensor payload ထုတ်ခြင်း
- Barometer sensor payload ထုတ်ခြင်း
- Magnetometer payload ထုတ်ခြင်း
- MuJoCo angular velocity ကို PX4 FRD frame conversion
- MuJoCo accelerometer/specific force payload conversion
- Quaternion ကို PX4/MAVLink attitude payload အဖြစ်တိကျ conversion
- PX4 motor output rotor index ကို XML actuator ID နှင့် map လုပ်ခြင်း

## 3. SITL transport — မစတင်ရသေး

လက်ရှိ transport အဆင့်တွင် ပါဝင်ရမည့်အလုပ်များကို
မရေးသေးပါ။

- UDP/TCP connection
- MAVLink message encoding/decoding
- HIL sensor message sending
- HIL actuator message receiving
- PX4 system/component ID အစဉ်
- Heartbeat နှင့် connection state
- Arm/disarm command handling
- Simulation reset/pause/resume
- PX4 timeout/watchdog စောင့်ရှောက်ခြင်း
- Real-time simulation synchronization

SITL transport အဆင့်က `sitl_bridge.py` သို့မဟုတ်
တစ်ခုထက်ပိုသော network bridge module များဖြင့်
implement လုပ်ရမည်။

## 4. Unit test အခြေအနေ

Unit test များတွင် pure conversion နှင့်
အခြေခံ MuJoCo adapter များကို စစ်ထားသည်။

```text
Pure conversion tests = pass
MuJoCo/PX4 basic adapter tests = pass
SITL transport tests = not implemented
PX4 protocol integration tests = not implemented
```

## 5. အနှစ်ချုပ်

လက်ရှိအခြေအနေ-

```text
Pure conversion       [##########] 80-100%
MuJoCo/PX4 adapter    [####------] ~40-50%
SITL transport        [----------] 0%
PX4 SITL integration  [----------] 0%
```

**ပြီးဆုံးပြီးသောအဆင့်**:

- Conversion logic
- Basic MuJoCo state read
- Basic normalized actuator mapping
- Disarm safety behavior
- Unit tests

**နောက်တစ်ဆင့်**:

1. PyMAVLink သို့မဟုတ် လက်ရှိ PX4 bridge library ကိုမှီတွဲမှု စစ်ပါ။
2. HIL sensor/actuator message contract ကို PX4/PX4 1.17 အရ စစ်ပါ။
3. Minimal UDP/MAVLink bridge ကို ရေးပါ။
4. MuJoCo stepping, PX4 transport နှင့် real-time sync ကို ချိတ်ပါ။
5. XML မပြင်ဘဲ လက်ရှိ actuator ၄ ခုကို SITL bridge တွင် စတင်သုံးပါ။

# Q6: Advanced MuJoCo/PX4 Adapter နှင့် Sensor/HIL Payload

## 1. Function Naming Standard

Adapter public function များကို အောက်ပါ naming pattern ဖြင့်
ရည်ရွယ်ချက်ကိုတိတိကျကျဖော်ထားမည်။

```text
read_*        -> MuJoCo data/current state မှ sensor/state payload ဖတ်ခြင်း
build_*       -> sensor payload များကို composite payload အဖြစ်ဖွဲ့ခြင်း
parse_*       -> transport/raw HIL payload ကို named Python data သို့ပြောင်းခြင်း
apply_*       -> PX4 output ကို MuJoCo data.ctrl သို့ထည့်ခြင်း
*_payload     -> MAVLink-independent Python dataclass/structured result
```

## 2. Advanced Function Names

Pure conversion functions:

```text
enu_to_ned()
ned_to_enu()
normalize_quaternion()
quaternion_multiply()
quaternion_to_rotation_matrix()
rotation_matrix_to_quaternion()
quaternion_mujoco_flu_to_px4_frd()
geodetic_to_local_ned()
local_ned_to_geodetic()
seconds_to_usec()
usec_to_seconds()
degrees_to_radians()
radians_to_degrees()
rpm_to_rad_per_sec()
rad_per_sec_to_rpm()
pressure_to_altitude()
altitude_to_pressure()
normalized_to_range()
range_to_normalized()
```

MuJoCo/PX4 adapter functions:

```text
read_world_position_enu()
read_world_velocity_enu()
read_world_quaternion_wxyz()
read_free_joint_angular_velocity()
read_drone_state()

read_px4_imu_payload()
read_px4_gps_payload()
read_px4_barometer_payload()
read_px4_magnetometer_payload()
build_px4_hil_sensor_payload()

get_actuator_addresses()
apply_disarmed_state()
apply_px4_normalized_actuator_outputs()
parse_px4_hil_actuator_payload()
apply_px4_hil_actuator_payload()
```

Function အမည်သည် frame နှင့် unit ကိုပေါ်လွှမ်းဖော်သင့်သည်။

```text
position_enu_m
position_ned_m
velocity_enu_mps
velocity_ned_mps
angular_velocity_frd_radps
timestamp_usec
pressure_pa
altitude_m
```

## 3. Payload Dataclasses

Adapter က MAVLink/PyMAVLink မသုံးဘဲ transport-neutral
Python dataclass များကိုထုတ်သည်။

```text
DroneState
PX4IMUPayload
PX4GPSPayload
PX4BarometerPayload
PX4MagnetometerPayload
PX4HILSensorPayload
PX4HILActuatorPayload
```

Payload ၏တည်ဆောက်ပုံ:

```text
PX4IMUPayload
  time_usec
  accelerometer_frd_mps2
  gyroscope_frd_radps

PX4GPSPayload
  time_usec
  latitude_deg
  longitude_deg
  altitude_msl_m
  velocity_ned_mps

PX4BarometerPayload
  time_usec
  pressure_pa
  altitude_m

PX4MagnetometerPayload
  time_usec
  magnetic_field_frd_tesla

PX4HILSensorPayload
  time_usec
  accelerometer_frd_mps2
  gyroscope_frd_radps
  magnetometer_frd_tesla
  barometer_altitude_m
  barometer_pressure_pa
  position_ned_m
  velocity_ned_mps
  attitude_quaternion_ned_frd_wxyz
  latitude_deg
  longitude_deg
  altitude_msl_m

PX4HILActuatorPayload
  time_usec
  normalized_outputs
```

## 4. Sensor Conversion Responsibilities

### IMU

`read_px4_imu_payload()` သည်-

- MuJoCo `qacc` မှ linear acceleration
- `model.opt.gravity` မှ gravity compensation
- MuJoCo body rotation မှ body-frame conversion
- MuJoCo FLU ကို PX4 FRD သို့ sign/frame conversion
- MuJoCo `qvel` angular velocity မှ gyro payload

ကိုလုပ်သည်။

### GPS

`read_px4_gps_payload()` သည် local MuJoCo/NED position ကို
origin lat/lon/altitude အပေါ်ပြောင်းသည့် geodetic payload ဖြစ်သည်။
NED local velocity ကိုပါထည့်သည်။

Small-region planar approximation သည် short-distance SITL
တွက်လုံလောက်သည်။ long-distance ဟီး။

### Barometer

`read_px4_barometer_payload()` သည် position altitude မှ
pressure/altitude payload ဆောက်သည်။
Sea-level pressure ကို parameter အဖြစ် override လုပ်နိုင်သည်။

### Magnetometer

`read_px4_magnetometer_payload()` သည် configurable Earth
magnetic vector ကို PX4-FRD body axes သို့ rotate ပြောင်းသည်။
Default magnetic vector 22 µT north၊ 0 east၊ -43 µT down ဖြစ်သည်။

### HIL Sensor

`build_px4_hil_sensor_payload()` သည် အထက် sensor payload
အားလုံးနှင့် attitude/quaternion/position/velocity/GPS data ကို
တစ်ခုတည်းသော payload အဖြစ်ဖွဲ့သည်။

### HIL Actuator

`parse_px4_hil_actuator_payload()` သည် raw control array ကို
named normalized rotor output dict သို့ပြောင်းသည်။

`apply_px4_hil_actuator_payload()` သည် payload ကို
`armed` state နှင့် actuator control range ဖြင့် MuJoCo
`data.ctrl` အပေါ်ထည့်သည်။

## 5. Advanced Module ကို အခြား PX4/MuJoCo Project တွင် သုံးလို့ရသလား

### frame_conversion.py

ဖြစ်နိုင်သည်။ Module မှာ MuJoCo, PX4, MAVLink, XML
imports မရှိသဖြင့် အခြား project သို့လွယ်ကူ copy/import လုပ်နိုင်သည်။

နေရာနဲ့ frame assumption ကို project အရပြင်ရမည့်အချက်-

- ENU/NED axis assumptions
- MuJoCo FLU/PX4 FRD transform
- Earth radius approximation
- Barometric sea-level constants
- Quaternion sign convention

Transport-independent ဖြစ်သဖြင့် other rover/aircraft model
အတွက် vector/unit helper များကိုအသုံးပြုနိုင်သည်။

### mujoco_px4_conversion.py

ဖြစ်နိုင်သော်လည်း complete drop-in မဟုတ်သေးပါ။
အခြား project တွင် adapters များကိုပြင်ရမည့်အချက်-

- XML free joint name (`root_free`)
- Drone body name (`capture_drone`)
- Rotor actuator names
- Actuator ctrlrange
- Free joint qpos/qvel addresses
- MuJoCo body/site names
- IMU site
- GPS origin
- Rotor mixing convention
- PX4 HIL payload schema

Module reusable ဖြစ်ရန် configurable constructor
သို့မဟုတ် dataclass mapping ကိုထပ်ထည့်ရမည်။

ဥပမာ reusable configuration:

```python
@dataclass(frozen=True)
class MuJoCoPX4AdapterConfig:
    body_name: str
    free_joint_name: str
    actuator_names: tuple[str, ...]
    origin_latitude_deg: float
    origin_longitude_deg: float
    origin_altitude_m: float
    sea_level_pressure_pa: float = 101325.0
```

Config object ကိုပြုလုပ်ပြီးမှ adapter function များကို
XML-specific name မပြသည့်အခြေအနေသို့ပြောင်းနိုင်သည်။

## 6. မတူညီသော PX4/HITL Project ၏ ပြောင်းလဲရမည့်အပိုင်း

- MAVLink encode/decode
- PX4 actuator 16-channel indexing
- HIL sensor message field names
- PX4 1.17 အတွက် HIL contract
- body attitude convention
- sensor noise/filter
- arm/disarm and simulation state
- UDP/TCP endpoint

Q1/Q2/Q3 conversion core သည် project များအကြားအသုံးပြုနိုင်သော်လည်း
protocol/transport သည် PX4 version-specific ဖြစ်၍
`sitl_bridge.py` ထဲတွင်သာထားသင့်သည်။

## 7. Unit Test အခြေအနေ

Unit tests 16 ခုကို pass ထားပြီးပါပြီ။

```text
Pure conversion tests                  pass
ENU/NED tests                          pass
Timestamp/unit tests                   pass
Barometer/GPS conversion tests         pass
Quaternion conversion tests            pass
Initial MuJoCo state tests             pass
Disarmed actuator tests                pass
Normalized actuator range tests        pass
PX4 HIL IMU payload shape tests        pass
PX4 HIL GPS/barometer/magnetometer tests pass
Combined HIL sensor payload test       pass
PX4 HIL actuator parser test           pass
```

## 8. Q5 Progress Update

Q5 တွင် sensor/HIL payload များကို မပြီးသေးသည်ဟုရေးထားခဲ့သော်လည်း
အခု payload/dataclass/adapter အဆင့်မှာ ပြီးစီးနေပြီ။

```text
Pure conversion       [##########] completed
MuJoCo/PX4 adapter    [##########] basic + sensor/HIL payload completed
SITL transport        [----------] not implemented
PX4 SITL integration  [----------] not implemented
```

နောက်အဆင့်သည် MAVLink/HIL encoding နှင့် UDP/TCP transport ဖြစ်သည်။

# Q7: SITL ပြီးသည်နှင့် HITL က ဘာလိုလဲ၊ ပြီးတော့ရော?

## တိုတောင်းသောအဖြေ

SITL ပြီးသည်ဟုဆိုလိုသည်မှာ **flight stack software logic** ကို
simulated physics အောက် စမ်းပြီးပြီဖြစ်သည်။ HITL က
အဲဒီ software ကို actual flight controller hardware ပေါ်တွင်
မောင်းကာ **real board interfaces, timing, firmware နှင့် I/O** ကို
တစ်ခုပြိုင်စစ်ခြင်းဖြစ်သည်။

HITL သည် SITL နောက်ထပ်ဖြစ်သော်လည်း အတင်းလိုအပ်မှုမဟုတ်သည်။
Project အခြေအနေပေါ်မူတည်ပြီး အဆင့်လိုက်လုပ်သင့်သည်။

```text
Phase 1: MuJoCo standalone physics/controller
Phase 2: MuJoCo/PX4 SITL
Phase 3: PX4 HITL with real flight controller
Phase 4: Outdoor hardware flight test
```

## SITL တစ်ခုတည်းထဲရှိသည့် အကန့်အသတ်

SITL တွင် မစစ်နိုင်သည့်အရာများ-

- Physical UART/SPI/I2C/CAN/USB timing
- Flight controller clock and scheduling
- Real actuator/PWM/ESC behavior
- Real motor thrust, vibration, voltage sag
- Sensor electrical noise and calibration
- Peripheral initialization failure
- SD card/logging/blackbox behavior
- Thermal, EMI, connector and power issues
- Board-specific firmware bugs

SITL က သင်၏ code logic မှန်မမှန်ကိုကူမည်။ Board မဟုတ်
သို့မဟုတ် hardware peripheral မကောင်းစနစ်ကိုမဖော်ပြနိုင်သည်။

## HITL တွင်ဘာများလိုသလဲ

HITL အတွက် အောက်ပါလက်တွေ့ဆင်ဆာမ/ပစ္စည်းလိုအပ်နိုင်သည်။

| Component | SITL | HITL |
|---|---:|---:|
| PX4 software | PC process | Real flight controller |
| MuJoCo physics | Same PC | Same PC |
| Sensor data source | MuJoCo | Bridge to flight controller |
| Actuator output | Data payload | PWM/serial/CAN/USB interface |
| Clock/timing | Virtual | Real hardware |
| Motor/ESC | Not real | Simulator or safety isolation |
| Propellers | No | Should remain removed |

HITL စမ်းမယ်ဆိုရင် အနည်းဆုံး-

- PX4-compatible flight controller
- MuJoCo-to-board sensor transport
- Board-to-MuJoCo actuator transport
- UART/USB/network interface
- Serial/PWM/CAN wiring
- PX4 HIL firmware/configuration
- Bench power supply
- Propeller-free rotor test fixture
- E-stop and reset mechanism

## SITL နှင့် HITL Bridge ကွာခြားပုံ

SITL:

```text
MuJoCo -> Python sensor conversion -> PX4 SITL process
PX4 SITL process -> actuator payload -> MuJoCo
```

HITL:

```text
MuJoCo -> HIL sensor transport -> Physical flight controller
Physical flight controller -> actuator/PWM/CAN -> bridge hardware
Bridge hardware -> MuJoCo actuator mapping
```

Core `frame_conversion.py` နှင့် pure PX4/HIL payload
conversion များသည် HITL တွင်အများအားဖြင့်အကျိုးရှိနိုင်သော်လည်း
hardware-specific I/O နှင့် PX4 1.17 protocol ကိုနောက်ထပ်ထည့်ရမည်။

## Hitl လိုအပ်သည့်အပိုင်းများ

1. **Sensor injection**
   - IMU
   - Magnetometer
   - Barometer
   - GPS
   - Position/velocity/attitude

2. **Actuator extraction**
   - PX4 mixer output
   - PWM/ONESHOT/DShot/CAN actuation
   - Rotor-specific thrust/torque mapping

3. **Hardware transport**
   - UART/SPI/I2C/USB
   - UDP/MAVLink gateway
   - board/system/component IDs

4. **Safety**
   - Propellers removed
   - Electrical fuse/limit
   - E-stop
   - disarmed default
   - reset/kill state

5. **Timing**
   - PX4 clock domain
   - Sensor update rate
   - Transport latency
   - Watchdog and timeout

## PX4 v1.17 ကိုအသုံးပြုပါက

PX4 v1.17 HITL အတွက် Board firmware, HIL message schema
နှင့် actuator mapping ကို version-specific စစ်ရမည်။

လက်ရှိ project နှစ်ခုအနေဖြင့်-

```text
SITL       = software validation
HITL       = board + firmware + interface validation
Real flight = environmental + mechanical validation
```

PX4 1.17 HIL contract ပြောင်းနိုင်သဖြင့်
transport-specific code ကို pure conversion module နှင့်
`mujoco_px4_conversion.py` မှခွဲထားရမည်။

## လက်ရှိ project အတွက်အကြံ

နောက်တစ်ဆင့်အနေနှင့် SITL ကိုအရင်ပြီးစီးစေပါ။

```text
1. MAVLink/HIL transport
2. PX4 SITL arming/takeoff/hover test
3. Sensor and actuator unit/integration test
4. SITL stability and coordinate sign validation
5. Real board selected
6. PX4 v1.17 HITL protocol/configuration
7. Hardware HITL bench test
8. Optional real flight test
```

SITL မပြီးခင် hardware HITL စတင်ခြင်းသည်
transport bug၊ frame bug နှင့် board bug များကို တစ်ပြိုင်နက်
ရှာရသဖြင့် debugging လွယ်ကူမည်မဟုတ်ပါ။

## ဆုံးဖြတ်ချက်

- HITL ကို **ယခုချက်ချင်းမလိုသေးပါ**။
- SITL transport ပြီးသည်နှင့် HITL ကိုခြား module သို့
  တိုးချဲ့သင့်သည်။
- SITL သည် logic ကိုစစ်မယ်။
- HITL သည် actual PX4 board၊ firmware၊ transport နှင့် timing ကိုစစ်မယ်။
- Real flight သည် HITL မပြီးခင် မလုံခြုံသောကြောင့်
  အနည်းဆုံး SITL/HITL pass နှင့် hardware safety check အရင်လိုသည်။

# Q8: Transport-Neutral Dataclass သည် Companion Computer အတွက်လား၊ SITL အတွက်လား

## တိုတောင်းသောအဖြေ

Transport-neutral dataclass ကိုခွဲထားခြင်းသည်
**SITL အတွက်ဖြစ်သော architecture choice** ဖြစ်ပြီး
**companion computer ဖြစ်ရမည့်အချက်တခုတည်းပေါ် မမူတည်ပါ**။

သို့သော် ရည်ရွယ်ထားသည့် deployment တွင်
Python simulation bridge ကို companion PC သို့မဟုတ် Linux PC က
run လိမ့်မည်ဖြစ်၍ companion-computer-style application ဖြစ်နိုင်သည်။

## Dataclass များကိုဘာကြောင့်ထားသလဲ

Pure conversion နှင့် adapter module များကို
MAVLink library တန်ဖိုးများစွာ မသိအောင်ထားသည်။

ဒါက အောက်ပါအဆင့်တွေကိုခွဲနိုင်သည်။

```text
MuJoCo state
    -> transport-neutral Python payload
    -> MAVLink/PX4 SITL encode

PX4 MAVLink/HIL actuator
    -> transport-neutral Python payload
    -> MuJoCo data.ctrl
```

Example:

```python
payload = build_px4_hil_sensor_payload(model, data)

# payload မှ MAVLink encode
mavlink_message = mavlink.HIL_SENSOR(
    time_usec=payload.time_usec,
    xacc=payload.accelerometer_frd_mps2[0],
    yacc=payload.accelerometer_frd_mps2[1],
    zacc=payload.accelerometer_frd_mps2[2],
)
```

အထက် payload က transport အသစ်ရှိလျှင်လည်း
coordinate/unit logic ကိုပြန်မရေးနိုင်စေပါ။

## SITL ဖြစ်ခြင်း

SITL သည် PX4 ကို simulated computer process အဖြစ် runသည်။
PX4 နှင့် MuJoCo/Python bridge ကို UDP socket နှင့်
MAVLink message များဖြင့်ချိတ်နိုင်သည်။

```text
PX4 SITL process
  <--- MAVLink UDP --->
Python MuJoCo bridge
  <--- MuJoCo API --->
MuJoCo physics
```

Python bridge က 2 ခဏစုံတွင်-

- companion computer application
- ground station accessory
- local simulator service

ဖြစ်နိုင်သော်လည်း အလွန်အဓိကအချက်သည်
**PX4 software ရဲ့ hardware board မလိုဘဲ PC SITL run နေခြင်း** ဖြစ်သည်။

## Companion Computer ဖြစ်ခြင်း

Companion computer သည် PX4 flight controller အပြင်
Linux computer (Jetson, Raspberry Pi, x86) ဖြစ်နိုင်သည်။
Routing, vision, mission, telemetry, or bridge code များ runနိုင်သည်။

ပြင်ပ companion က PX4 ကို一般အားဖြင့်
MAVLink/serial/UDP ဖြင့်ချိတ်ပြီး PX4 actuator ကို
တိုက်ရိုက်မထိန်းခိုင်းဘဲ mission/vision logic ဆောင်ရွက်သည်။

လက်ရှိ Python MuJoCo bridge သည် companion computer တိုက်ရိုက်
mission logic မဟုတ်သေးဘဲ **simulator host/bridge** ဖြစ်သည်။

```text
PC/SITL host
  MuJoCo + Python adapter
        |
        | MAVLink UDP
        v
PX4 SITL
```

ဆော့ဖ်ဝဲကိုဆိုလျှင်-

- PX4 SITL ပြုလည်စာရင်းအောက် PC မတူပြီး MuJoCo host ဖြစ်နိုင်
- board ပါလာဆိုလျှင် HITL host ဖြစ်နိုင်
- real vehicle တွင် companion computer ဖြစ်သွားနိုင်

လက်ရှိအားဖြင့် project တစ်ခုတည်းကို
**companion computer** ဟုခိုင်းရန်မသင့်သေးပါ။

## Q8 အတွက် အတိအကျဆုံးကွဲ

| အချက် | လက်ရှိ MuJoCo bridge | Companion computer | SITL |
|---|---|---|---|
| PX4 software | Optional external PX4 | Flight stack external | PX4 process on PC |
| MuJoCo | Runs locally | Optional | Runs locally |
| MAVLink | Future transport | Often used | Used over UDP |
| Python conversion | Yes | Optional | Yes |
| Flight controller hardware | No | PX4 hardware on vehicle | No |
| Purpose | Physics/bridge | Mission/perception | Software validation |

## MAVLink/PyMAVLink မသုံးထားခြင်းအကြောင်း

မသုံးထားခြင်းသည် လုပ်ငန်းစဉ်ကိုရှောင်ရန်မဟုတ်ပါ။
SITL transport ကိုနောက်ဆင့်ဖြစ်အောင်
**stepwise implementation** လုပ်ရန်ဖြစ်သည်။

လက်ရှိ module များအားဖြင့်-

```text
MuJoCo sensor state -> payload dataclass
```

ကို ပြုလုပ်ပြီးပြီ။

နောက်ဆင့်:

```text
payload dataclass -> PyMAVLink HIL_SENSOR
PyMAVLink HIL_ACTUATOR_CONTROLS -> payload dataclass
```

ဟုပြုလုပ်ရမည်။

## Companion Computer သုံးပြီး SITL ပြုလုပ်ခြင်း

HITL/SITL ရှိနေသော်လည်း လက်ရှိ PC ကို companion-style
Linux host အဖြစ်သုံးနိုင်သည်။

```text
Companion/Simulator PC
  + MuJoCo
  + Python adapter
  + MAVLink UDP bridge
          |
          v
PX4 SITL or physical flight controller
```

ပုံပြင်မိုင်းရာမှကြီးသည်-

- **SITL**: PX4 process run on PC
- **HITL**: PX4 on physical board
- **Companion computer**: external Linux computer role
- **Transport-neutral adapter**: အပေါ်၃ခုကို မခွဲသော်လည်း reusable design

## SITL/HITL နှင့် Payload များ၏ အသုံးချမှု

| Payload | SITL | HITL | Companion app |
|---|---|---|---|
| DroneState | Yes | Yes | Optional |
| IMU | Yes | Yes | Optional |
| GPS | Yes | Yes | Optional |
| Barometer | Yes | Yes | Optional |
| Magnetometer | Yes | Yes | Optional |
| HIL actuator | Yes | Yes | Optional |

Payload များကို companion app မှတွဲသုံးနိုင်သော်လည်း
HIL sensor/actuator အဓိက ရည်ရွယ်ချက်မှာ SITL/HITL ဖြစ်သည်။

## အနှစ်ချုပ်

Transport-neutral dataclass များသည်
**companion computer မဟုတ်ဘဲ SITL/HITL adapter ၏
reusable payload shape** ဖြစ်သည်။

လက်ရှိ Python script များသည်
**simulation host/MuJoCo bridge** ပေါ်အခြေခံသည်။

နောင် companion computer ဖြင့် PX4 real vehicle တွင်
တိုးထည့်မည်ဆိုပါက transport-neutral payload များသည်
MAVLink transport အပေါ်အပေါ်ထပ်သုံးနိုင်သော်လည်း
companion-app/mission logic ကိုမထည့်ရသေးပါ။

# PX4 v1.17 SITL Integration Result

## လက်ရှိပြုလုပ်ချက်

`/home/mr_robot/Desktop/PX4-Autopilot` ၏ PX4 v1.17 branch ကို
လက်ရှိ MuJoCo bridge နှင့် ချိတ်ဆက်ထားသည်။

Added files:

- [sitl_transport.py](/home/mr_robot/Desktop/Git/mujoco/myanmar_readme/drone/01_sitl/scripts/sitl_transport.py)
- [run_px4_sitl.sh](/home/mr_robot/Desktop/Git/mujoco/myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh)
- [test_sitl_transport.py](/home/mr_robot/Desktop/Git/mujoco/myanmar_readme/drone/01_sitl/scripts/tests/test_sitl_transport.py)

## Integration transport

PX4 1.17 `simulator_mavlink` သည် port 4560 တွင်
TCP client အဖြစ် bridge server ကိုဆက်သွားသည်။

```text
MuJoCo
  -> build_px4_hil_sensor_payload()
  -> PyMAVLink HIL_SENSOR/HIL_GPS/HIL_STATE_QUATERNION
  -> tcpin:0.0.0.0:4560
  -> PX4 simulator_mavlink

PX4 HIL_ACTUATOR_CONTROLS
  -> TCP 4560
  -> parse_px4_hil_actuator_payload()
  -> MuJoCo data.ctrl
```

## PX4 launch

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --seconds 20
```

Fast/no-real-time smoke test:

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --seconds 8 \
  --no-real-time
```

Runner သည် အောက်ပါ PX4 autostart ကိုအသုံးပြုသည်။

```text
PX4_SYS_AUTOSTART=10016
PX4_SIM_MODEL=none
PX4_HOME_LAT=16.8661
PX4_HOME_LON=96.1951
PX4_HOME_ALT=50
```

## Verification result

PX4 v1.17 smoke test မှ အောင်မြင်ထားသည်။

- TCP simulator connection = connected
- `simulator_mavlink` = running
- PX4 lockstep initial time = initialized
- HIL_SENSOR/HIL_GPS/HIL_STATE_QUATERNION = encoded
- HIL actuator receive = parsed
- disarmed motor output = 0
- Unit tests = 17 pass

## လက်ရှိ limitation

- PX4 arming/takeoff/hover mission မပြုလုပ်ရသေး
- EKF/GPS/magnetometer calibration မပြည့်စုံသေး
- MuJoCo XML actuator physics/yaw torque အပြည့်အဝမပါ
- Real HIL hardware မချိတ်ရသေး
- Long-running real-time stability မအတည်ပြုရသေး