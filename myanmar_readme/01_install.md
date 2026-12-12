# MuJoCo တပ်ဆင်နည်း

ဒီလမ်းညွှန်မှာ Ubuntu ရဲ့ မူလ Python 3.10 ကို မထိခိုက်စေဘဲ Python 3.11
သီးသန့်တပ်ဆင်ပြီး MuJoCo **4.1.0** ကို အသုံးပြုပုံကို ဖော်ပြထားပါတယ်။
MuJoCo Python package ထဲမှာ MuJoCo library ပါဝင်တဲ့အတွက် library ကို
သီးခြား download လုပ်စရာမလိုပါ။
အောက်ပါ command များကို repository root (`mujoco/`) မှ run ပါ။ Python script
run မလုပ်မီ ROS 2 environment ကိုရှင်းပြီး `myanmar_readme/.venv` ကို activate
လုပ်ပါ။

## Ubuntu system Python ကို မပြောင်းပါနှင့်

Ubuntu ရဲ့ system tools နဲ့ module အချို့က `/usr/bin/python3` ပေါ်မှာ
မူတည်ပါတယ်။ ဒါကြောင့် system Python ကို အစားထိုးခြင်း၊ `python3` symlink
ပြောင်းခြင်း၊ `sudo pip install` သုံးခြင်း မလုပ်ပါနှင့်။ အဲဒီလိုလုပ်ပါက
Ubuntu package များ ပျက်ခြင်း သို့မဟုတ် အလုပ်မလုပ်ခြင်း ဖြစ်နိုင်ပါတယ်။

Python 3.11 ကို user-level tool နဲ့ သီးခြားရယူပြီး project တစ်ခုချင်းစီအတွက်
virtual environment သုံးပါမယ်။ ဒီနည်းက Python 3.10 နဲ့ Ubuntu ရဲ့ Python
module များကို မပြောင်းလဲစေပါ။

## ၁။ Python 3.11 environment ပြင်ဆင်ရန် (Ubuntu)

Ubuntu ရဲ့ package manager မှ `pipx` တပ်ဆင်ပါ။ `pipx` သည် command-line
application များကို system Python ထဲမှာ တိုက်ရိုက်မတပ်ဆင်ဘဲ သီးခြား
environment ထဲတွင် ထည့်သွင်းပေးသည့် tool ဖြစ်ပါတယ်။

```bash
cd "$(git rev-parse --show-toplevel)"
sudo apt update
sudo apt install pipx
pipx ensurepath
```

`pipx ensurepath` ပြီးပါက terminal ကိုပိတ်ပြီး အသစ်ပြန်ဖွင့်ပါ။ ထို့နောက်
`uv` ကို သီးသန့်တပ်ဆင်ပြီး Python 3.11 ကို ရယူပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
pipx install uv
uv python install 3.11
```

MuJoCo project ဖိုလ်ဒါထဲမှာ Python 3.11 သုံးမယ့် virtual environment
ဖန်တီးပြီး ဖွင့်ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
uv venv --python 3.11 myanmar_readme/.venv
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
```

ဖွင့်ပြီးပါက terminal prompt ရှေ့မှာ `(.venv)` ကို တွေ့ရတတ်ပါတယ်။
ဒီ environment ထဲမှာသာ MuJoCo ကို တပ်ဆင်ပါ။

## ၂။ MuJoCo 4.1.0 တပ်ဆင်ရန်

Virtual environment ဖွင့်ထားစဉ် MuJoCo ဗားရှင်းကို အတိအကျ သတ်မှတ်ပြီး
တပ်ဆင်ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
uv pip install "mujoco==4.1.0"
```

## ၃။ တပ်ဆင်မှု အောင်မြင်ကြောင်း စစ်ဆေးရန်

အောက်ပါ command များမှာ environment အတွင်းရှိ Python 3.11 နဲ့ MuJoCo 4.1.0
ကို အသုံးပြုနေကြောင်း စစ်ဆေးပေးပါတယ်။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
python --version
python -c "import sys, mujoco; print(sys.executable); print(mujoco.__version__)"
```

ရလဒ်မှာ Python `3.11.x`၊ executable လမ်းကြောင်းမှာ project ရဲ့ `.venv`
ပါဝင်ခြင်း၊ MuJoCo version မှာ `4.1.0` ဖြစ်ခြင်းတို့ကို စစ်ဆေးပါ။
နောက်တစ်ကြိမ်အသုံးပြုရာတွင် project ဖိုလ်ဒါထဲကနေ အောက်ပါ command ဖြင့်
environment ကို ပြန်ဖွင့်ပါ။

```bash
cd "$(git rev-parse --show-toplevel)"
unset PYTHONPATH
source myanmar_readme/.venv/bin/activate
```

အသုံးပြုပြီး environment မှထွက်ရန် `deactivate` ကို run ပါ။

## ပြဿနာဖြေရှင်းရန်

- **Python version က 3.10 ဖြစ်နေဆဲ:** Virtual environment ကို ဖွင့်ထား
  ကြောင်းစစ်ပြီး `python --version` နဲ့ စစ်ပါ။ Environment မဖွင့်ရသေးပါက
  ROS 2 environment ကိုရှင်းပြီး `source myanmar_readme/.venv/bin/activate`
  ကို run ပါ။
- **`No module named 'mujoco'`:** `.venv` ကို ဖွင့်ထားကြောင်း စစ်ပြီး
  `uv pip install "mujoco==4.1.0"` ကို ထပ် run ပါ။
- **MuJoCo version မတူခြင်း:** `uv pip show mujoco` နဲ့စစ်ပြီး
  version `4.1.0` မဟုတ်ပါက environment ထဲမှာ
  `uv pip install --reinstall "mujoco==4.1.0"` ကို run ပါ။
- **`uv` command မတွေ့ခြင်း:** `pipx ensurepath` ပြီးနောက် terminal ကို
  ပိတ်ပြီးပြန်ဖွင့်ထားကြောင်း စစ်ပါ။
- **Viewer မပွင့်ပါ:** Viewer သည် desktop graphical environment လိုအပ်ပါတယ်။
  Headless server မှာ simulation ကို run နိုင်သော်လည်း viewer window
  ပွင့်မည်မဟုတ်ပါ။

ထို့နောက် [အသုံးပြုနည်း](./02_how_to_use.md) မှာ model ဖွင့်ခြင်းနဲ့
simulation လုပ်ခြင်းကို ဆက်လက်လေ့လာနိုင်ပါတယ်။ အသေးစိတ်ကို
[တရားဝင် Python စာတမ်း](https://mujoco.readthedocs.io/en/stable/python.html)
မှာ ကြည့်ပါ။
