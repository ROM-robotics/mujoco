# လက်ရှိ adapter architecture နှင့် refactor API

ဒီစာတမ်းသည် လက်ရှိ implementation ၏ module boundaries၊ public API၊ coordinate
conversion နှင့် transport behavior ကို ဖော်ပြသည်။

## Module responsibilities

| Module | တာဝန် |
|---|---|
| `frame_conversion.py` | NumPy-based vector၊ quaternion၊ unit၊ geodetic နှင့် timestamp helpers |
| `mujoco_px4_conversion.py` | Transport-neutral payload dataclasses နှင့် မူလ Catchy compatibility functions |
| `adapter_config.py` | `DroneAdapterConfig`, `RotorConfig` နှင့် JSON validation; MuJoCo/MAVLink imports မရှိ |
| `drone_adapter.py` | `MuJoCoPX4Adapter`၊ named model lookup၊ sensor conversion၊ actuator mapping၊ geometry validation၊ PX4 parameter export |
| `sitl_transport.py` | MAVLink 2 connection၊ sensor send scheduling၊ actuator receive/hold/timeout၊ simulation stepping |
| `px4_contract.py` | Local PX4 source/build/uORB/parameters/MAVLink schema နှင့် DDS source-topic inspection |
| `run_px4_sitl.sh` | PX4 startup environment၊ generic runtime isolation၊ bridge/viewer/test startup၊ cleanup |
| `check_sitl_connection.py` | Running Catchy/QGC connection health check; flight commands မပို့ |
| `hover_test.py` | Automated arm/takeoff/hover/recovery/land/disarm နှင့် truth-based metrics |

## Data flow

```text
MjModel / MjData
  → MuJoCoPX4Adapter.sensor_payload()
  → PX4HILSensorPayload
  → SITLTransport → HIL_SENSOR / HIL_GPS / HIL_STATE_QUATERNION
  → PX4 simulator_mavlink → uORB → estimator / controller / allocator

HIL_ACTUATOR_CONTROLS.controls[channel]
  → MuJoCoPX4Adapter.parse_controls()
  → PX4HILActuatorPayload
  → apply_controls() → data.ctrl[actuator_id]
```

Model အသစ်အတွက် adapter class/config ကို သုံးပါ။ မူလ helper functions
`read_drone_state()`, `read_px4_imu_payload()`, `build_px4_hil_sensor_payload()`၊
`parse_px4_hil_actuator_payload()` နှင့် `apply_px4_hil_actuator_payload()` တို့က
Catchy names / default motor order နှင့် ကိုက်ညီသည့် compatibility API ဖြစ်သည်။

## Public adapter API

| API | အလုပ် |
|---|---|
| `DroneAdapterConfig.from_json(path)` | Paths ကို JSON location နှင့်နှိုင်း resolve လုပ်ပြီး config စစ်သည် |
| `MuJoCoPX4Adapter(model, data, config)` | IDs/addresses cache လုပ်ပြီး model contract စစ်သည် |
| `sensor_payload(latitude, longitude, altitude)` | Current state မှ transport-neutral HIL sensor payload ထုတ်သည် |
| `parse_controls(timestamp, controls, armed=True)` | Configured wire channels ကို named normalized outputs အဖြစ် ပြောင်းသည် |
| `apply_controls(payload, armed)` | Output ကို actuator ctrlrange နှင့် map လုပ်သည် |
| `stop()` | Configured rotor controls zero လုပ်သည် |
| `update_visuals(applied, armed)` | Configured visual geoms ကို animate လုပ်သည် |
| `px4_parameters()` / `description()` | Allocator parameters / model diagnostic dictionary ထုတ်သည် |

Network မဖွင့်ဘဲ adapter API ကို စမ်းရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python - <<'PY'
from pathlib import Path
import sys
import mujoco

sys.path.insert(0, str(Path("myanmar_readme/drone/01_sitl").resolve()))
from scripts.adapter_config import DroneAdapterConfig
from scripts.drone_adapter import MuJoCoPX4Adapter

config = DroneAdapterConfig.from_json(
    "myanmar_readme/drone/01_sitl/scripts/configs/hexacopter.json"
)
model = mujoco.MjModel.from_xml_path(config.model_path)
data = mujoco.MjData(model)
adapter = MuJoCoPX4Adapter(model, data, config)
payload = adapter.sensor_payload(16.8661, 96.1951, 50.0)
print("position NED:", payload.position_ned_m)
print("attitude NED/FRD:", payload.attitude_quaternion_ned_frd_wxyz)
print("actuators:", config.actuator_names)
print("PX4 rotor count:", adapter.px4_parameters()["CA_ROTOR_COUNT"])
PY
```

## Frames၊ units နှင့် timestamps

Default Catchy world သည် ENU (East, North, Up)၊ body သည် FLU (Forward, Left, Up)
ဖြစ်သည်။ PX4 state သည် NED / FRD ဖြစ်သည်။ Config က NWU/NED world နှင့် FRD body
ကိုလည်း ရွေးနိုင်ပြီး gravity direction ကို စစ်သည်။

```text
ENU → NED: (E, N, U) → (N, E, -U)
NWU → NED: (N, W, U) → (N, -W, -U)
FLU → FRD: (F, L, U) → (F, -L, -U)
R_ned_frd = C_world_to_ned × R_world_body × C_body_to_frd.T
```

Quaternion order သည် `(w, x, y, z)` ဖြစ်သည်။ IMU acceleration သည် body-frame
specific force (gravity compensation ပါပြီး) `m/s²`၊ gyro သည် `rad/s` ဖြစ်သည်။
Native MuJoCo IMU မသုံးပါက free-joint acceleration နှင့် gravity မှ တွက်ပြီး
offset IMU site ရှိလျှင် tangential/centripetal terms ကိုပါ ထည့်သည်။
Native accel/gyro သုံးပါက site frame မှ configured body frame သို့ ပြောင်းပေးသည်။

| Internal value | MAVLink conversion |
|---|---|
| `data.time` seconds | integer microseconds |
| Position / velocity | NED metres / m/s |
| GPS lat/lon / altitude | degrees × 1e7 / metres MSL × 1000 |
| GPS horizontal speed / course | cm/s / centidegrees; stationary course unknown |
| Barometer Pa | hPa |
| Magnetometer Tesla | Gauss (`×1e4`) |
| HIL state acceleration m/s² | milli-g |

GPS နှင့် barometer သည် တူညီသော MSL origin ကို သုံးသည်။ Local geodetic conversion
သည် small-region approximation ဖြစ်သည်။ Magnetic field သည် config-defined
vector ဖြစ်ပြီး default သည် Yangon setup အတွက်ဖြစ်သည်။

## Transport behavior

- TCP server default: `tcpin:0.0.0.0:4560`။ PX4 က simulator TCP client ဖြစ်သည်။
- Source ID `42/100`၊ accepted PX4 target default `1/1`။ MAVLink 2 encoder/parser
  သုံးပြီး wrong system/component motor packets ကို ဖယ်သည်။
- IMU 250 Hz၊ GPS 10 Hz၊ ground truth 50 Hz။ GPS/state rate သည် IMU rate ထက်
  မကျော်ရ၊ အားလုံး physics step rate ထက် မကျော်ရ။
- Queue ကို bounded drain လုပ်ပြီး နောက်ဆုံး timestamp ရှိ valid rotor command
  ကို သုံးသည်။ Disarmed packet တွင် nonfinite motor values ရှိလည်း controls zero လုပ်သည်။
- Message ကြားတွင် command ကို hold လုပ်သည်။ Wall-clock `0.5 s` မရပါက controls
  zero၊ startup `15 s` အတွင်း actuator stream မရပါက timeout error ဖြစ်သည်။
- `SITL transport ready` သည် socket ဖွင့်ပြီးကြောင်း၊ `PX4 actuator stream connected`
  သည် actuator message ရပြီးကြောင်း ဖြစ်သည်။
- Model time နောက်ပြန်သွားပါက controls zero လုပ်ပြီး paired PX4/bridge restart တောင်းသည်။
- Barometer noise `0.1 Pa`၊ magnetometer noise `1e-8 Tesla`၊ fixed seed `0` သုံးသည်။
- Optional range/vision data ကို state send cadence တွင် ပို့သည်။ Ground-truth
  messages က estimator output ကို အစားမထိုးပါ။

Bridge CLI options ကို ကြည့်ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python myanmar_readme/drone/01_sitl/scripts/sitl_transport.py --help
```

## Model validation နှင့် allocator export

Selected root body / free joint နှင့် named actuator addresses ကို ရှာသည်။ Rotor
force axis၊ fixed gain၊ zero-based nonnegative ctrlrange၊ rigid attachment၊ yaw
reaction torque၊ control rank နှင့် weight/thrust capacity ကို စစ်သည်။
Geometry ကို center of mass နှင့်နှိုင်းပြီး FRD သို့ ပြောင်းကာ `CA_ROTOR*`၊
`PWM_MAIN_FUNC*`၊ initial `MPC_THR_HOVER` နှင့် sensor voting/EKF mode ကို ထုတ်သည်။
Rotor array index သည် PX4 motor index ဖြစ်ပြီး wire `channel` နှင့် သီးခြားဖြစ်သည်။
Unused PWM channels ကို disable လုပ်ပေးသည်။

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

## Tests နှင့် runtime checks

Tests သည် frame/quaternion/unit conversions၊ renamed/sparse six-rotor model၊
offset native IMU၊ nonzero qpos addresses၊ invalid model/config၊ actuator timeout၊
MAVLink wire encoding၊ optional sensor frames၊ rate scheduling၊ PX4 schema နှင့်
hover metric limits တို့ကို စစ်သည်။ လက်ရှိ suite တွင် tests 67 ခုရှိသည်။

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python -m unittest discover -s myanmar_readme/drone/01_sitl/scripts/tests -v
```

Actual flight/uORB results ကို [hover validation](05_hover_validation.md) တွင်
ကြည့်ပါ။ uXRCE-DDS ရှိပြီးသား topics အတွက် topic bridge အသစ် မလိုပါ။ Optional
ROS 2 layer နှင့် custom-topic လိုအပ်ချက်ကို [export guide](06_export_adaptors_to_other_mujoco_4.1.0_drones_project.md)
တွင် ဖော်ပြထားသည်။
