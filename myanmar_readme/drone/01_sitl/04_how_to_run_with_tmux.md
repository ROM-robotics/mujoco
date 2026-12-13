# tmuxinator နှင့် Catchy / PX4 / QGC connection trials

[01_catchy_only.yml](../../.tmuxinator/02_catchy_only/01_catchy_only.yml) သည်
session `B Y N T E C H` ကို ဖန်တီးသည်။ လက်ရှိ YAML က PX4၊ MuJoCo viewer နှင့်
QGroundControl ကို အတူဖွင့်သည်။

| Window | Command / behavior |
|---|---|
| `CatchyDrone` | `run_px4_sitl.sh --viewer` → PX4 + Catchy `--sitl` viewer |
| `qgc` | `/home/mr_robot/Documents/QGroundControl-x86_64.AppImage` |

လိုအပ်ချက်များသည် `tmux`, `tmuxinator`, GUI desktop၊ project venv နှင့်
`~/Desktop/PX4-Autopilot/build/px4_sitl_default/bin/px4` ဖြစ်သည်။
YAML root / QGC path မိမိစက်နှင့်မကိုက်ပါက YAML ထဲတွင် ပြောင်းပါ။

## 1. Interactive session စတင်ရန်

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
tmuxinator start -p myanmar_readme/.tmuxinator/02_catchy_only/01_catchy_only.yml
```

tmux ကို detach လုပ်ရန် `Ctrl+b` ပြီး `d` နှိပ်ပါ။ Detach လုပ်ခြင်းက processes
ကို မရပ်ပါ။ Detached session ပြန်ဝင်ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
tmux attach-session -t "B Y N T E C H"
```

Session တစ်ခုလုံး ရပ်ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
tmux kill-session -t "B Y N T E C H"
```

MuJoCo runner က ၎င်းစတင်ထားသော PX4 process/descendants ကို cleanup လုပ်သည်။
အမည်တူ session ရှိပြီးသားအခြေအနေကို အရင်စစ်ပြီး မိမိလိုချိန်မှ ပိတ်ပါ။

## 2. `test_trials` ဖြင့် connection စစ်ရန်

Trial တစ်ကြိမ်၊ wall-clock 120 seconds စမ်းရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
bash myanmar_readme/drone/test_trials 1 120
```

Trial နှစ်ကြိမ်၊ တစ်ကြိမ်လျှင် 180 seconds စမ်းရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
bash myanmar_readme/drone/test_trials 2 180
```

Arguments မပေးလျှင် default သည် trial တစ်ကြိမ် / 120 seconds ဖြစ်သည်။
Script က session ကို detached စပြီး duration ပြည့်ချိန် သို့မဟုတ် failure/interrupt
ဖြစ်ချိန်တွင် ဖန်တီးထားသော session ကို ပိတ်သည်။ အမည်တူ session ရှိပြီးသားဆို
၎င်းကို မထိဘဲ error ထုတ်သည်။

## စစ်ဆေးသည့်အရာများ

`check_sitl_connection.py` သည် အောက်ပါအချက်များကို စစ်သည်။

1. tmux panes `CatchyDrone` နှင့် `qgc` ရှိခြင်း။
2. PX4 `1/1` မှ fresh HEARTBEAT နှင့် ATTITUDE telemetry ရခြင်း။
3. `MAV_SYS_ID` parameter read request/response ရခြင်း။
4. PX4 GCS link `18570 → 14550` တွင် received GCS heartbeat အမှန်တကယ်ရှိခြင်း။
5. Bridge actuator stream connected ဖြစ်ပြီး နောက်ဆုံး timeout state မဖြစ်ခြင်း။

Startup အတွက် အများဆုံး 30 seconds စောင့်သည်။ Trial duration က 30 ထက်တိုပါက
အဲဒီ duration အတွင်းသာ စောင့်သည်။ ချိတ်ပြီးနောက် health failure ဖြစ်လျှင် nonzero
exit code ဖြင့် trial fail လုပ်သည်။ Heartbeat/attitude freshness limit သည် 5 seconds ဖြစ်သည်။

Checker သည် UDP `14540` ကို သုံးပြီး parameter read သာတောင်းသည်။ GCS heartbeat
ကို ကိုယ်တိုင်မပို့သဖြင့် QGC မရှိခြင်းကို checker က ဖုံးမပေးပါ။ MAVSDK/MAVROS
သို့မဟုတ် အခြား process က `14540` သုံးနေပါက trial မစမီ ရပ်ထားပါ။

ဒီ script က connection validation ဖြစ်သည်။ Arm/takeoff command ကို အလိုအလျောက်
မပို့ပါ။ Flight stability အတွက် [automated hover test](05_hover_validation.md) ကို သုံးပါ။

## QGroundControl ဖြင့် manual စမ်းရန်

Trial duration မကန့်သတ်လိုပါက interactive tmuxinator session ကို သုံးပါ။

- QGC UDP `14550` link မှ vehicle ပေါ်လာသည်အထိ စောင့်ပါ။ Link မပေါ်ပါက
  Application Settings → Comm Links တွင် UDP `14550` ကို စစ်ပါ။
- PX4 preflight checks pass ဖြစ်ပြီးမှ arm/takeoff လုပ်ပါ။
- Armed idle တွင် propellers ဖြည်းဖြည်းလည်ပြီး output မြင့်လာလျှင် ပိုမြန်လည်သည်။
- Land လုပ်ပြီး ground ပေါ်ရောက်မှ disarm လုပ်ပါ။

## Logs နှင့် troubleshooting

Log files ကို `test_trials` ခေါ်သည့် working directory တွင် သိမ်းသည်။ ဒီစာတမ်း၏
blocks အတိုင်း run လျှင် repository root တွင် အောက်ပါဖိုင်များ ရှိမည်။

```text
output_YYYYMMDD_HHMMSS.txt
output_YYYYMMDD_HHMMSS_panes/trial_1/CatchyDrone.log
output_YYYYMMDD_HHMMSS_panes/trial_1/qgc.log
output_YYYYMMDD_HHMMSS_panes/trial_1/mavlink_status.log
```

Pane logs သည် tmux scrollback ထဲရှိ နောက်ဆုံး output ဖြစ်သည်။ Failure ဖြစ်သော်လည်း
session မပိတ်မီ logs ကို ဖမ်းရန် ကြိုးစားသည်။ tmux pane အသက်ရှင်နေတာတစ်ခုတည်းကို
success မသတ်မှတ်ပါ။

Running session ၏ Catchy output ကို ကိုယ်တိုင်ကြည့်ရန်:

```bash
cd ~/Desktop/Git/mujoco
# Unset Python path
unset PYTHONPATH
# Activate environment
source myanmar_readme/.venv/bin/activate
# Run command
tmux capture-pane -p -S -2000 -t "B Y N T E C H:CatchyDrone"
```

| Symptom | စစ်ရန် |
|---|---|
| Session already exists | Existing session ကို attach လုပ်စစ်ပါ၊ လိုလျှင် stop block ကို သုံးပါ |
| No PX4 actuator stream | PX4 startup log၊ TCP 4560၊ model/config errors |
| QGC heartbeat missing | QGC pane/AppImage၊ UDP 14550၊ PX4 GCS status |
| Parameter/telemetry missing | UDP 14540 conflict၊ PX4 startup completion |
| Generic runner ကိုပါ ထပ်ဖွင့်မရ | tmux session / other SITL ကို အရင်ရပ်ပါ |

Generic model workflow သည် သီးခြား runtime directory နှင့် config-driven parameters
သုံးသည်။ ဤ tmux YAML သည် မူလ Catchy `--viewer` mode ကို ခေါ်နေဆဲဖြစ်သည်။
