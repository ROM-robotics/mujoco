# MuJoCo 4.1.0 drone project များသို့ PX4 v1.17 adapter ပြန်သုံးခြင်း

ဒီ adapter ကို body/joint/rotor အမည် မတူသော fixed-pitch multicopter များအတွက်
JSON configuration ဖြင့် ပြန်သုံးနိုင်ပါပြီ။ Target PX4 checkout က
`/home/mr_robot/Desktop/PX4-Autopilot` ရှိ `v1.17.0-23-g505a10dabb` ဖြစ်ပြီး
MuJoCo version သည် `4.1.0` ဖြစ်သည်။ Model အသစ်တစ်ခုစီ၏ flight stability ကို
၎င်း၏ geometry၊ mass/inertia၊ thrust capacity နှင့် controller tuning အရ ထပ်စမ်းရမည်။

လက်ရှိ build header နှင့် executable တွင် `v1.17.0-20-gdd6c361cf7` ဖြစ်နေသည်။
အောက်ပါ runtime results သည် အဲဒီ binary အတွက်ဖြစ်ပြီး checkout `-23` ကို
rebuild ပြီးစမ်းထားသည်ဟု မဆိုလိုပါ။ Compatibility report တွင် နှစ်ခုလုံးကို
သီးခြားဖော်ပြပြီး source/build revision မတူခြင်းကို warning ပြသည်။

## MAVLink / uORB / ROS 2 တို့၏ တာဝန်

```text
MuJoCo model + sensors
  → MuJoCoPX4Adapter
  → MAVLink 2 / TCP 4560
  → PX4 simulator_mavlink
  → uORB sensor topics → estimator → controllers → control allocator
  → actuator_motors → pwm_out_sim → actuator_outputs_sim
  → HIL_ACTUATOR_CONTROLS → configured MuJoCo actuator channels

QGroundControl ↔ PX4 MAVLink UDP 14550
MAVSDK/MAVROS ↔ PX4 offboard MAVLink UDP 14540
ROS 2 ↔ Micro XRCE-DDS Agent ↔ PX4 uxrce_dds_client ↔ selected uORB topics
```

MuJoCo Python process က uORB ကို တိုက်ရိုက် publish မလုပ်ပါ။ PX4 firmware က
MAVLink messages ကို uORB အဖြစ် ပြောင်းပေးသည်။ MAVLink SITL run ရန် ROS 2
သို့မဟုတ် DDS agent မလိုပါ။ ROS 2 က mission/perception/offboard control လုပ်မည်ဆိုမှ
DDS layer ကို ထပ်အသုံးပြုပါ။

## ပြန်သုံးရမည့် ဖိုင်များ

`scripts/` မှ အောက်ပါဖိုင်များကို project အသစ်၏ package folder တစ်ခုထဲ copy လုပ်ပါ။

- `__init__.py`, `adapter_config.py`, `drone_adapter.py`
- `frame_conversion.py`, `mujoco_px4_conversion.py`, `sitl_transport.py`
- PX4 launch / compatibility inspection ပါလိုလျှင် `px4_contract.py` နှင့် `run_px4_sitl.sh`
- Automated flight validation အတွက် `hover_test.py`

အခြား project ၏ Python ဖိုင်ထဲ ထည့်သုံးရန် API example (repository root မှ တိုက်ရိုက် run သည့် command မဟုတ်ပါ):

```python
import mujoco
from my_adapter.adapter_config import DroneAdapterConfig
from my_adapter.sitl_transport import SITLTransport

config = DroneAdapterConfig.from_json("configs/my_drone.json")
model = mujoco.MjModel.from_xml_path(config.model_path)
data = mujoco.MjData(model)
transport = SITLTransport(model, data, adapter_config=config)
try:
    transport.run(seconds=20, real_time_sync=True)
finally:
    transport.close()
```

`my_adapter` သည် အထက်ဖိုင်များ copy လုပ်ထားသော package folder အမည်ဖြစ်သည်။
Shell launcher ကိုလည်း မိမိ package folder ထဲမှ run နိုင်ပြီး မူလ repository
layout မလိုပါ။ Project ၏ `.venv/bin/python` ကို ရှာပေးသည်။ မတွေ့လျှင်
`PYTHON_BIN=/absolute/path/to/python` သို့မဟုတ် PATH မှ interpreter အမည်ပေးပါ။

Python dependencies သည် `mujoco==4.1.0`, `numpy`, `pymavlink` ဖြစ်သည်။
ဒီစာတမ်းရှိ runnable Bash blocks တစ်ခုချင်းစီတွင် repository path / environment setup ပါသည်။
စမ်းထားသည့် environment က Python 3.11 / NumPy 2.4.6 / PyMAVLink 2.4.50 ဖြစ်ပြီး
[portable requirements](scripts/requirements-portable.txt) ကို project environment တွင်
install လုပ်နိုင်သည်။
`mujoco_px4_conversion.py` ၏ မူလ helper functions များသည် Catchy naming နှင့်
ကိုက်ညီသော compatibility API ဖြစ်သည်။ Model အသစ်အတွက် `MuJoCoPX4Adapter`
သို့မဟုတ် `SITLTransport(adapter_config=...)` ကို သုံးပါ။

## Model contract

- Selected drone သည် worldbody အောက်တွင် တိုက်ရိုက်ရှိသော free root body ဖြစ်ရမည်။
- `body_name`, `free_joint_name` ကို config တွင် သတ်မှတ်ပါ။ qpos/qvel index ကို
  zero ဟု မယူပါ။ World ထဲတွင် အခြား free bodies ရှိနိုင်သည်။
- World convention: `ENU`, `NWU`, `NED`။ Body convention: `FLU`, `FRD`။
  NED world ဆိုပါက gravity သည် positive Z ဖြစ်ရမည်။
- Rotor 4–12 ခု၊ parallel upward thrust၊ fixed actuator gain၊ bias မရှိသော
  MuJoCo site-force actuators ကို လက်ခံသည်။ `ctrlrange` သည် zero မှစရမည်။
  Control unit သည် XML gain/gear အတိုင်းဖြစ်ပြီး Newton ဖြစ်ရမည်ဟု မယူပါ။
- Rotor torque gear တွင် yaw reaction moment ပါရမည်။ Roll/pitch/yaw/thrust
  controllability rank နှင့် weight ထက် maximum thrust များခြင်းကို စစ်ပေးသည်။
- Rotor နှင့် IMU sites သည် drone နှင့် rigidly attached ဖြစ်ရမည်။ Selected
  vehicle အတွင်း articulated joints၊ tilting rotors၊ reversible motors၊
  joint/RPM/plugin transmissions၊ fixed-wing/VTOL များအတွက် custom adapter လိုသည်။
- Animated rotor geoms ရွေးပါက collision ပိတ်ထားရမည်။ Visual animation က
  thrust/actuator dynamics ကို မပြောင်းပါ။

## Configuration

[Catchy quad](scripts/configs/catchy.json) နှင့်
[hexacopter](scripts/configs/hexacopter.json) configs ကို စတင်အသုံးပြုနိုင်သည်။
Model path သည် JSON ဖိုင်တည်နေရာနှင့် relative ဖြစ်သည်။ CLI `--model` ဖြင့်
override လုပ်ပါက command ခေါ်သည့် directory နှင့် relative ဖြစ်သည်။

```json
{
  "model_path": "../models/my_drone.xml",
  "body_name": "my_uav",
  "free_joint_name": "floating_base",
  "world_frame": "ENU",
  "body_frame": "FLU",
  "rotors": [
    {"actuator": "engine_front_right", "channel": 0},
    {"actuator": "engine_rear_left", "channel": 1},
    {"actuator": "engine_front_left", "channel": 2},
    {"actuator": "engine_rear_right", "channel": 3}
  ]
}
```

`rotors` array အစဉ်သည် PX4 motor index ဖြစ်သည်။ `channel` သည် zero-based
`HIL_ACTUATOR_CONTROLS.controls[]` output slot ဖြစ်သည်။ နှစ်ခု မတူနိုင်ပါ။
Hex example တွင် motor 6 ခုအတွက် channels `0, 2, 4, 6, 8, 10` ကို သုံးထားသည်။
Exporter က `PWM_MAIN_FUNC3=102` ကဲ့သို့ physical output assignment ကိုပါ ထုတ်ပေးသည်။

## IMU နှင့် optional sensors

`imu_site` သတ်မှတ်ထားပါက rotational/tangential/centripetal acceleration ကို
sensor position အရ ထည့်တွက်သည်။ MuJoCo native sensors ရှိလျှင်:

```json
{
  "imu_site": "imu_center",
  "accelerometer_sensor": "native_accel",
  "gyroscope_sensor": "native_gyro",
  "rangefinder_sensor": "downward_range",
  "range_min_m": 0.05,
  "range_max_m": 10.0,
  "publish_vision_odometry": false
}
```

ဒီ entries များကို အပြည့်အစုံ model config ထဲ ထည့်ပါ။ Native accel/gyro sensors
နှစ်ခုလုံးသည် `imu_site` ပေါ်တွင်ရှိရမည်။ Rotated site frame ကို PX4 FRD body
frame သို့ ပြန်ပြောင်းပေးသည်။ `rangefinder_sensor` သည် FRD +Z အောက်ဘက်ကိုကြည့်သော
MuJoCo rangefinder ဖြစ်ရမည်။ Out-of-range readings ကို maximum ထက်ကျော်သော
distance နှင့် low signal quality ဖြင့် ပို့သည်။

`publish_vision_odometry=true` သည် **ideal simulated vision** ကို explicit
ဖွင့်ခြင်းဖြစ်သည်။ `ODOMETRY` တွင် NED position/quaternion၊ BODY_FRD velocity၊
finite covariance နှင့် quality ပါသည်။ ပုံမှန်အားဖြင့် false ဖြစ်သည်။
Hex example က interface စမ်းရန် true ထားသည်။ GPS မပါဘဲ vision fusion သုံးမည်ဆိုပါက
PX4 `EKF2_EV_CTRL`, delay/noise/frame alignment များကို သီးခြား configure/validate
လုပ်ရမည်။ ODOMETRY ပို့ရုံဖြင့် GPS-denied navigation ပြီးပြီဟု မဆိုလိုပါ။

Sensor rates သည် IMU 250 Hz၊ GPS 10 Hz၊ ground truth/optional range/vision
50 Hz ဖြစ်သည်။ Bridge CLI မှ `--imu-hz`, `--gps-hz`, `--state-hz` ဖြင့် ပြောင်းနိုင်သည်။
GPS/state rate သည် IMU rate ထက် မကျော်ရ၊ အားလုံး physics step rate ထက် မကျော်ရ။ Physics step နှင့် period မစားပြတ်လျှင်
အလှည့်ကျ steps ဖြင့် requested average rate ကို ထိန်းသည်။

Transport တွင် fixed random seed ဖြင့် barometer noise `0.1 Pa` နှင့်
magnetometer noise `0.01 µT` standard deviation ထည့်ထားသည်။ လုံးဝမပြောင်းသော
ideal measurements ကို PX4 sensor voter က stuck/stale ဟု မသတ်မှတ်စေရန် ဖြစ်သည်။
GPS origin ပြောင်းပါက ဒေသနှင့်ကိုက်သော `magnetic_field_ned_tesla` vector ကိုလည်း
config တွင် ပြောင်းပါ။ Default `(40.9e-6, 0, 17.2e-6)` သည် လက်ရှိ Yangon setup
အတွက် fixed field ဖြစ်ပြီး global geomagnetic model မဟုတ်ပါ။

## PX4 parameters နှင့် compatibility စစ်ရန်

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python myanmar_readme/drone/01_sitl/scripts/drone_adapter.py \
  --config myanmar_readme/drone/01_sitl/scripts/configs/hexacopter.json \
  --px4-params /tmp/hex_adapter.env
```

Local PX4 compatibility စစ်ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python myanmar_readme/drone/01_sitl/scripts/px4_contract.py \
  --px4-dir /home/mr_robot/Desktop/PX4-Autopilot \
  --config myanmar_readme/drone/01_sitl/scripts/configs/hexacopter.json \
  --output /tmp/hex_compatibility.json
```

Rotor sites ကို body center of mass နှင့်နှိုင်း၍ FRD coordinates ပြောင်းပြီး
`CA_ROTOR_COUNT`, `CA_ROTOR*_PX/PY/PZ`, relative `CA_ROTOR*_CT`, reaction
moment/thrust ratio `CA_ROTOR*_KM`, `PWM_MAIN_FUNC*` ကို တွက်ပေးသည်။
အလေးချိန်/maximum thrust ratio မှ initial `MPC_THR_HOVER` ကို ခန့်မှန်းပေးသည်။
Primary IMU/magnetometer တစ်ခုနှင့်ကိုက်ညီသော sensor-voting / EKF mode ကိုပါ ရွေးသည်။
ဒါသည် controller PID tuning အစားထိုးခြင်း မဟုတ်ပါ။

Compatibility tool သည် local PX4 version၊ build modules၊ generated uORB topic
declarations၊ exported parameter names/ranges နှင့် PyMAVLink v2 schema ကို စစ်သည်။
`dds_topics.yaml` မှ ROS 2 topic names/types ကို ဖတ်ထုတ်ပေးသည်။ Binary ရှိရုံကို
flight validation ဟု မသတ်မှတ်ပါ။ Source/build metadata check နှင့် runtime hover
test နှစ်ခုလုံးကို သီးခြားသုံးပါ။

## Run နည်း

အရင် SITL session ကိုရပ်ထားပါ။ Generic runner သည် config တစ်ခုစီအတွက်
`/tmp/mujoco_px4_*` working directory ဖန်တီးပြီး parameter files/logs ကို ခွဲထားသည်။
မူလ Catchy/Gazebo parameter store ကို မထိပါ။ `PX4_RUN_DIRECTORY` ဖြင့် မိမိ path
ရွေးနိုင်ပြီး `PYTHON_BIN`, `PX4_DIRECTORY` ဖြင့် interpreter/PX4 path ကို ပြောင်းနိုင်သည်။
ဒီ bundled runner သည် instance 0 / MAV_SYS_ID 1 အတွက်ဖြစ်သည်။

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

Viewer မဖွင့်ဘဲ sensor/actuator link စမ်းရန် `--viewer` အစား `--seconds 20` သုံးပါ။
Hover/recovery/land/disarm ကို အလိုအလျောက်စမ်းရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
bash myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --generic-hover-test \
  --config myanmar_readme/drone/01_sitl/scripts/configs/hexacopter.json \
  --hover-seconds 30 --disturbance-newtons 1 \
  --output-dir /tmp/hex_hover
```

Existing `test_trials` သည် Catchy/QGC connection test အဖြစ် ဆက်သုံးနိုင်သည်။
Generic runner က local ports `4560`, `14540`, `18570` ရှိပြီးသားဖြစ်ပါက ရပ်သည်။
Model time reset လုပ်မည်ဆိုပါက PX4 နှင့် bridge ကို တွဲ၍ restart လုပ်ပါ။
Timestamp နောက်ပြန်သွားခြင်းကို bridge က motor controls zero လုပ်ပြီး error ပြသည်။

## MAVLink → uORB mapping

| Interface | PX4 internal topics / path |
|---|---|
| `HIL_SENSOR` | `sensor_accel[_fifo]`, `sensor_gyro[_fifo]`, `sensor_mag`, `sensor_baro` → `vehicle_imu`, `vehicle_magnetometer`, `vehicle_air_data` |
| `HIL_GPS` | `sensor_gps` → EKF |
| `HIL_STATE_QUATERNION` | `vehicle_attitude_groundtruth`, `vehicle_angular_velocity_groundtruth`, `vehicle_local_position_groundtruth`, `vehicle_global_position_groundtruth` |
| `HIL_ACTUATOR_CONTROLS` | `actuator_motors` → `pwm_out_sim` → `actuator_outputs_sim` → wire packet |
| `DISTANCE_SENSOR` | `distance_sensor` |
| `ODOMETRY` with VISION type | `vehicle_visual_odometry` |
| MAVLink command / acknowledgment | `vehicle_command` / `vehicle_command_ack` via telemetry MAVLink link |

Ground-truth topics ကို ပို့ခြင်းက estimator output ကို အစားမထိုးပါ။ Arm/disarm
နှင့် actuator output ကို PX4 က ဆက်ထိန်းသည်။ Message အသစ်မရလျှင် နောက်ဆုံး
command ကို အများဆုံး `0.5 s` ထိန်းပြီး timeout/disarm တွင် controls zero လုပ်သည်။
Wrong system/component မှ motor packet ကို လက်မခံပါ။

## Optional ROS 2 / DDS

uXRCE-DDS သုံးနေပြီး လိုသော topics များ `dds_topics.yaml` ထဲ ပါပြီးသားဆို
DDS bridge အသစ်ရေးရန် မလိုပါ။ Custom topic မပါသေးမှ mapping/message definitions
ပြင်ပြီး PX4 rebuild လုပ်ရန်လိုသည်။ ROS 2 application မသုံးသေးလျှင် လက်ရှိ
MAVLink SITL အတွက် DDS live test ကို ဆက်လုပ်ရန် မလိုသေးပါ။

Local v1.17 `dds_topics.yaml` တွင် အောက်ပါ topics ရှိသည်။

| Direction | ROS 2 topic | Message type |
|---|---|---|
| PX4 → ROS 2 | `/fmu/out/vehicle_status` | `px4_msgs::msg::VehicleStatus` |
| PX4 → ROS 2 | `/fmu/out/vehicle_attitude` | `px4_msgs::msg::VehicleAttitude` |
| PX4 → ROS 2 | `/fmu/out/vehicle_local_position` | `px4_msgs::msg::VehicleLocalPosition` |
| PX4 → ROS 2 | `/fmu/out/vehicle_odometry` | `px4_msgs::msg::VehicleOdometry` |
| PX4 → ROS 2 | `/fmu/out/sensor_combined` | `px4_msgs::msg::SensorCombined` |
| PX4 → ROS 2 | `/fmu/out/vehicle_command_ack` | `px4_msgs::msg::VehicleCommandAck` |
| ROS 2 → PX4 | `/fmu/in/offboard_control_mode` | `px4_msgs::msg::OffboardControlMode` |
| ROS 2 → PX4 | `/fmu/in/trajectory_setpoint` | `px4_msgs::msg::TrajectorySetpoint` |
| ROS 2 → PX4 | `/fmu/in/vehicle_command` | `px4_msgs::msg::VehicleCommand` |
| ROS 2 → PX4 | `/fmu/in/vehicle_visual_odometry` | `px4_msgs::msg::VehicleOdometry` |

PX4 build နှင့်ကိုက်သော `px4_msgs` definitions၊ Micro XRCE-DDS Agent နှင့်
သင့်လျော်သော ROS 2 QoS လိုသည်။ MAVLink vision နှင့် ROS 2 vision publisher ကို
တူညီသော estimator source ထဲ တစ်ပြိုင်နက် မပို့ပါနှင့်။ ဒီအလုပ်တွင် DDS source/build
contract ကို စစ်ထားပြီး ROS 2 agent နှင့် live DDS exchange ကို မစမ်းထားပါ။

## လက်တွေ့စစ်ဆေးမှုနှင့် အကန့်အသတ်

Unit tests 67 ခု pass ထားပြီး [hover validation](05_hover_validation.md) တွင်
နောက်ဆုံး measurements နှင့် ပြန်စမ်းရန် commands ရှိသည်။

Validation artifacts ကို `results/portable_catchy/`, `results/portable_hexacopter/`
နှင့် [compatibility report](results/portable_contract.json) တွင် သိမ်းထားသည်။
Metrics/trajectory files သည် MuJoCo truth ကို အခြေခံသည်။ `uorb_snapshot.txt`
တွင် local PX4 listener ဖြင့် ဖမ်းထားသော runtime topic snapshots ပါသည်။
CSV motor columns သည် actuator သို့ apply လုပ်ထားသော `ctrl` values ဖြစ်သည်။
ပေးထားသော quad/hex examples တွင် Newton ဖြစ်ပြီး custom gain/gear သုံးသော model
အတွက် physical thrust ကို ၎င်း၏ actuator scaling ဖြင့် အဓိပ္ပာယ်ဖော်ရမည်။

| Model | 30 s hover အမြင့်လွဲမှု max | Horizontal error max | Roll/pitch max | Hover/recovery/land |
|---|---:|---:|---:|---|
| Catchy quad | 1.43 cm | 14.51 cm | 0.141° | pass |
| Hexacopter / sparse channels | 2.23 cm | 24.65 cm | 0.152° | pass |

နှစ်မျိုးလုံးတွင် 2 m target၊ 30 s hover၊ 1 N push / 0.5 s၊ 15 s recovery နှင့်
land/disarm ကို စမ်းထားသည်။ Hexacopter တွင် rangefinder/vision topics အပါအဝင်
uORB topics 12 ခု data ရရှိကြောင်း snapshot မှ အတည်ပြုထားသည်။ Quad တွင် core
topics 10 ခုကို စစ်ထားသည်။ Hex horizontal error က 25 cm limit နားကပ်နေသောကြောင့်
ပိုတိကျသော position hold အတွက် model-specific tuning နှင့် ပိုကြာသော runs လိုသေးသည်။

Modules နှင့် launcher ကို repository အပြင်ဘက် သီးခြား `/tmp` project သို့ copy
လုပ်ပြီး Python package import နှင့် 8 s MAVLink/SITL connection ကိုလည်း
[export test log](results/portable_export.log) ဖြင့် စစ်ထားသည်။

Supported core သည် fixed multicopter SITL sensor/actuator exchange ဖြစ်သည်။
HITL hardware I/O၊ fixed-wing airspeed/aerodynamics၊ VTOL tilt/servo mixing၊
optical-flow camera model၊ battery/motor realism၊ all-weather flight နှင့်
ROS 2 offboard mission validation များကို ဒီ bridge က အလိုအလျောက် မဖြည့်ပေးပါ။
Model အသစ်တိုင်းမှာ hover/recovery test ကို pass ဖြစ်အောင် သီးခြားစစ်ပါ။

## PX4 references

- [v1.17 uORB messaging](https://docs.px4.io/v1.17/en/middleware/uorb)
- [v1.17 uXRCE-DDS](https://docs.px4.io/v1.17/en/middleware/uxrce_dds)
- [v1.17 DDS topics](https://docs.px4.io/v1.17/en/middleware/dds_topics)
- Local source: `src/modules/simulation/simulator_mavlink/SimulatorMavlink.cpp`,
  `src/modules/simulation/pwm_out_sim/`, `src/modules/control_allocator/` နှင့်
  `src/modules/uxrce_dds_client/dds_topics.yaml`။
