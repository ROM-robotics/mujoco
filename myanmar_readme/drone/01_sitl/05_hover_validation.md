# PX4 / MuJoCo hover နှင့် recovery validation

၂၀၂၆-၁၂-၁၃ တွင် config-based adapter ဖြင့် Catchy quad နှင့် hexacopter နှစ်မျိုးလုံးကို
arm → takeoff → settling → hover → push/recovery → land → disarm အစအဆုံး စမ်းထားပြီး
pass ဖြစ်သည်။ အောက်ပါ metrics သည် `results/portable_*` artifacts မှဖြစ်သည်။

## စမ်းထားသည့် setup

| အချက် | တန်ဖိုး |
|---|---|
| MuJoCo / Python | 4.1.0 / 3.11 |
| PX4 checkout | `v1.17.0-23-g505a10dabb` |
| စမ်းထားသည့် binary | `v1.17.0-20-gdd6c361cf7` |
| PX4 startup | `10016`, `PX4_SIM_MODEL=none`၊ generic per-model parameters |
| Physics timestep | 0.002 seconds |
| Target height | စတင် ground pose ထက် 2 m |
| Settling / hover | Target altitude နားရောက်ပြီး 8 s settling၊ 30 s hover |
| Disturbance / recovery | ENU +X သို့ 1 N / 0.5 s၊ ထို့နောက် 15 s recovery |
| Sampling | 20 Hz၊ hover window တွင် 600 samples |

Controller သည် PX4 ဖြစ်သည်။ Standalone Python feedback controller ကို မသုံးပါ။
Measurements သည် MuJoCo truth ဖြစ်ပြီး PX4 local-position estimate ကို CSV ထဲ
သီးခြားသိမ်းထားသည်။ 600 samples အကြား first/last time difference သည် 29.948 s
ဝန်းကျင်ဖြစ်ပြီး phase ကို simulation 30 s run ထားသည်။

## လက်ရှိ validation ရလဒ်

| Measurement | Pass limit | Catchy quad | Hexacopter |
|---|---:|---:|---:|
| Hover altitude error max | 20 cm | 1.43 cm | 2.23 cm |
| Hover altitude RMSE | — | 0.96 cm | 1.82 cm |
| Hover horizontal error max | 25 cm | 14.51 cm | 24.65 cm |
| Hover absolute roll/pitch max | 5° | 0.141° | 0.152° |
| Hover speed max | 0.30 m/s | 0.0243 m/s | 0.0295 m/s |
| Recovery နောက်ဆုံး 5 s altitude error max | 20 cm | 0.62 cm | 2.19 cm |
| Recovery နောက်ဆုံး 5 s horizontal error max | 25 cm | 13.98 cm | 22.38 cm |
| Land/disarm | complete | pass | pass |
| Recorded sensor faults | none | none | none |

Catchy mass `3.44432 kg` / rotor 4 ခု / maximum တစ်ခုလျှင် `15 N` ဖြစ်သည်။
Hex mass `2 kg` / rotor 6 ခု / maximum တစ်ခုလျှင် `12 N` ဖြစ်သည်။ Hover thrust
ပျမ်းမျှသည် Catchy တစ်ခုလျှင် `8.447 N`၊ hex တစ်ခုလျှင် `3.270 N` ဝန်းကျင်ဖြစ်သည်။
Hex horizontal error သည် 25 cm limit နားကပ်နေသောကြောင့် ပိုတိကျသော position hold
အတွက် model-specific tuning နှင့် ပိုကြာသော repeated runs လိုသေးသည်။

uORB snapshots တွင် quad core topics 10 ခု၊ hex တွင် `distance_sensor` နှင့်
`vehicle_visual_odometry` အပါအဝင် topics 12 ခု data ရှိကြောင်း ဖမ်းထားသည်။
Snapshot flags ကို metrics ထဲ သိမ်းထားပြီး flight pass/fail ဆုံးဖြတ်ချက်က
hover/recovery limits၊ complete land/disarm နှင့် recorded sensor faults ကို သုံးသည်။

## Catchy test ပြန် run ရန်

လက်ရှိ SITL၊ tmux trial နှင့် UDP 14540 သုံးသော client များကို အရင်ရပ်ပါ။
အောက်ပါ command က auto arm/takeoff/land/disarm လုပ်သည်။

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
bash myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh \
  --generic-hover-test \
  --config myanmar_readme/drone/01_sitl/scripts/configs/catchy.json \
  --height 2 --hover-seconds 30 --settle-seconds 8 \
  --disturbance-newtons 1 \
  --output-dir /tmp/catchy_hover_check
```

## Hexacopter test ပြန် run ရန်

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
  --height 2 --hover-seconds 30 --settle-seconds 8 \
  --disturbance-newtons 1 \
  --output-dir /tmp/hex_hover_check
```

တွန်းအားမပါသော calm hover သာစမ်းရန် `--disturbance-newtons 0` သုံးပါ။
Hover duration သည် အနည်းဆုံး 5 s၊ height သည် `(0, 5)` m၊ disturbance သည်
`0–5 N` ဖြစ်ရမည်။ Runner default mode flag `--hover-test` ကလည်း Catchy test
ဖြစ်သော်လည်း အပေါ် block က နောက်ဆုံး artifacts နှင့်တူသော generic config workflow ဖြစ်သည်။

## Test output နှင့် timeout

`--output-dir` ထဲတွင် `trajectory.csv`, `metrics.json` နှင့် success ဖြစ်လျှင်
`uorb_snapshot.txt` ထုတ်ပေးသည်။ Runner က local `px4-listener` directory ကို
test သို့ပေးထားသဖြင့် failure တွင် health/estimator uORB diagnostics ထုတ်သည်။
PX4/test stdout log လိုပါက shell redirection ဖြင့် သီးခြားသိမ်းပါ။

```text
metrics.json          # overall/hover/recovery pass၊ limits၊ command ACKs၊ model info
trajectory.csv        # time၊ phase၊ ENU truth position/velocity၊ attitude၊ motors၊ PX4 estimate
uorb_snapshot.txt     # successful flight အဆုံးတွင် PX4 listener snapshots
```

Bridge startup timeout `15 s` / actuator timeout `0.5 s` ဖြစ်သည်။ Flight harness
တွင် arming/takeoff/landing/disarming time limits နှင့် overall simulation `180 s` /
wall-clock `240 s` limits ရှိသည်။ Generic runner က TCP 4560၊ UDP 14540/18570
သုံးနေပါက မစပါ။ Fail ဖြစ်ပါက nonzero exit code ပြန်ပြီး runner သည် ၎င်း၏ PX4 ကို ပိတ်သည်။

## Sensor-voter ပြင်ဆင်မှု

Ideal stationary pressure/magnetic field မပြောင်းလဲခြင်းကို PX4 voter က stale/stuck
ဟု သတ်မှတ်နိုင်သဖြင့် transport တွင် deterministic Gaussian measurement noise
ထည့်ထားသည်။ Barometer standard deviation `0.1 Pa`၊ magnetometer `0.01 µT`၊ seed `0`
ဖြစ်သည်။ Generic single-primary-IMU/magnetometer mode တွင် yaw alignment ရရှိပြီး
arming health checks ဖွင့်ထားသောအခြေအနေဖြင့် စမ်းထားသည်။

## Artifacts

- Catchy: [metrics](results/portable_catchy/metrics.json),
  [trajectory](results/portable_catchy/trajectory.csv),
  [uORB snapshot](results/portable_catchy/uorb_snapshot.txt),
  [PX4/test log](results/portable_catchy/px4.log)
- Hex: [metrics](results/portable_hexacopter/metrics.json),
  [trajectory](results/portable_hexacopter/trajectory.csv),
  [uORB snapshot](results/portable_hexacopter/uorb_snapshot.txt),
  [PX4/test log](results/portable_hexacopter/px4.log)
- [Compatibility report](results/portable_contract.json)
- [Exported package connection test log](results/portable_export.log)

`results/baseline/`, `results/disturbance/` နှင့် `results/hover_validation.png` သည်
portable adapter validation မတိုင်မီ run များ၏ artifacts ဖြစ်သည်။ အပေါ် summary
table အတွက် `portable_catchy` / `portable_hexacopter` metrics ကို အသုံးပြုထားသည်။

## Unit tests ပြန်စစ်ရန်

လက်ရှိ suite တွင် tests 67 ခု pass ထားသည်။

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
python -m unittest discover -s myanmar_readme/drone/01_sitl/scripts/tests -v
```

ဒီရလဒ်သည် လက်ရှိ models၊ calm environment နှင့် mild horizontal push အတွက်ဖြစ်သည်။
Real flight၊ motor/ESC realism၊ varying wind နှင့် live ROS 2/DDS operation ကို
အတည်ပြုထားခြင်း မပါပါ။ Model အသစ်အတွက် test ကို သီးခြားပြန်လုပ်ပါ။
