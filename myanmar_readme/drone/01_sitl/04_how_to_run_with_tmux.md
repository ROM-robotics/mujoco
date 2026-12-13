# MuJoCo + PX4 SITL ကို tmuxinator ဖြင့် run စမ်းရန်

`myanmar_readme/drone/test_trials` script သည်
`myanmar_readme/.tmuxinator/02_catchy_only/01_catchy_only.yml` ကို အသုံးပြုပြီး
PX4 SITL နှင့် MuJoCo Catchy Drone ကို အကြိမ်ရေသတ်မှတ်၍ စတင်စမ်းသပ်သည်။
YAML ထဲရှိ MuJoCo window သည်
`myanmar_readme/drone/01_sitl/scripts/run_px4_sitl.sh --viewer` ကို run ပြီး
၎င်းက PX4 SITL ကို `/home/mr_robot/Desktop/PX4-Autopilot` မှ စတင်ကာ
MuJoCo bridge နှင့် viewer ကို ဖွင့်ပေးသည်။ Viewer ကိုပိတ်ခြင်း သို့မဟုတ်
tmux session ကိုပိတ်ခြင်းအခါ PX4 process ကိုပါ ရှင်းလင်းပိတ်ပေးသည်။
Gazebo သုံးစဉ်က `PX4_GZ_WORLD`,
`PX4_SIM_MODEL=gz_x500_mono_cam` နှင့် `-i 1` တို့ကို ဒီ setup မှာ မသုံးပါ။
Runner ၏ default များဖြစ်သော `PX4_SYS_AUTOSTART=10016` နှင့်
`PX4_SIM_MODEL=none` ကို အသုံးပြုကာ Gazebo environment ကိုလည်း ပိတ်ထားသည်။
PX4 control allocator ၏ rotor position များကို MuJoCo model ၏ rotor တည်နေရာနှင့်
ကိုက်ညီအောင် သတ်မှတ်ထားသည်။

တစ်ကြိမ်သာ အပြန်အလှန် run လိုပါက repository root မှ tmuxinator ဖြင့် စတင်ပါ။

```bash
tmuxinator start -p myanmar_readme/.tmuxinator/02_catchy_only/01_catchy_only.yml
```

ရပ်ရန်:

```bash
tmux kill-session -t "B Y N T E C H"
```

Trial အကြိမ်ကြိမ် run စမ်းပါက တစ်ခုစီတွင် သတ်မှတ်ချိန်အတွင်း tmux session
အသက်ရှင်နေကြောင်း စစ်ပြီး အဲဒီ session ကိုသာ ရပ်ပေးသည်။ အခြား tmux session
သို့မဟုတ် process များကို မရပ်ပါ။

## QGroundControl ဖြင့် စမ်းသပ်ရန်

စတင်ချိန်တွင် drone သည် MuJoCo ကြမ်းပြင်ပေါ်တွင် disarmed အနေအထားဖြင့်ရှိပြီး
motor output သုညဖြစ်သည်။ QGroundControl သည် PX4 ၏ MAVLink UDP `14550` link ကို
အလိုအလျောက် တွေ့သင့်သည်။ QGC တွင် link မပေါ်ပါက
**Application Settings → Comm Links** တွင် UDP link ကို `14550` port ဖြင့်
ဖွင့်ထားကြောင်း စစ်ပါ။

1. QGC တွင် vehicle ချိတ်ဆက်ပြီး arm လုပ်ပါ။ Armed ဖြစ်မှ MuJoCo rotor များ
   လည်ပြီး thrust ထွက်မည်။
2. QGC ၏ takeoff command ပေးပြီး အမြင့်တက်/hover ဖြစ်ကြောင်း ကြည့်ပါ။
3. QGC မှ land လုပ်ပြီး ကြမ်းပြင်ပေါ်ရောက်မှ disarm လုပ်ပါ။

လိုအပ်ချက်များမှာ `tmux`, `tmuxinator`, `myanmar_readme/.venv` နှင့် GUI
အသုံးပြုနိုင်သော desktop session ဖြစ်သည်။ YAML ထဲတွင် QGroundControl ကို
`/home/mr_robot/Documents/QGroundControl-x86_64.AppImage` မှ စတင်ရန်
သတ်မှတ်ထားသည်။ မိမိစက်တွင် path ကွာပါက
`myanmar_readme/.tmuxinator/02_catchy_only/01_catchy_only.yml` ထဲက path ကို
ပြင်ပါ။

## Run နည်း

Repository root မှ အောက်ပါအတိုင်း run ပါ။ ပထမ argument သည် trial အရေအတွက်၊
ဒုတိယ argument သည် trial တစ်ခုစီအတွက် စောင့်မည့် စက္ကန့်ဖြစ်သည်။

```bash
unset PYTHONPATH
cd ~/Desktop/Git/mujoco
bash myanmar_readme/drone/test_trials 2 180
```

Default တန်ဖိုးများဖြစ်သော trial ၁ ကြိမ်၊ တစ်ကြိမ်လျှင် ၁၂၀ စက္ကန့်ကို
အသုံးပြုလိုပါက argument မပေးဘဲ run နိုင်သည်။

```bash
unset PYTHONPATH
cd ~/Desktop/Git/mujoco
bash myanmar_readme/drone/test_trials
```

အခြား directory မှ run လိုပါက repository ၏ absolute path ဖြင့် script ကို
ခေါ်ပါ။ Script သည် ကိုယ်တိုင် repository root သို့ `cd` လုပ်ပြီး
`PYTHONPATH` ကိုရှင်းကာ project `.venv` ကို activate လုပ်သည်။

```bash
unset PYTHONPATH
cd ~/Desktop/Git/mujoco
bash myanmar_readme/drone/test_trials 3 60
```

Run log ကို စတင်ခေါ်သည့် directory ထဲရှိ `output_YYYYMMDD_HHMMSS.txt` တွင်
သိမ်းသည်။ Trial အားလုံးအောင်မြင်ပါက session ကို အလိုအလျောက်ပိတ်သည်။
ရပ်တန့်ရန် `Ctrl+C` နှိပ်နိုင်သည်။ အမည်တူ tmux session (`B Y N T E C H`)
ရှိနေပါက script သည် အဲဒီ session ကို မထိဘဲ error ပြပြီး ထွက်မည်ဖြစ်သောကြောင့်
မိမိစစ်ဆေးပြီးမှ အောက်ပါအတိုင်း ပိတ်ပါ။

```bash
tmux kill-session -t "B Y N T E C H"
```