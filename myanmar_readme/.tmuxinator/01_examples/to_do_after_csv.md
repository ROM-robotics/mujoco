### $\color{cyan}{\text{csv ထွက်တာနဲ့ flight log ကို copy ကူးပါ။}}$

Run တိုင်း `px4-logs` နဲ့ `px4-logs_csv` ထဲက အရင် `.ulg` နဲ့ CSV ဖိုင်တွေကို ဖျက်ပြီး folder နှစ်ခုကို အသစ်ဆောက်ပါမယ်။

```bash
# csv ထွက်တာနဲ့ flight log ကို copy ကူးပါ။

# export USER_LOG_DIR_NAME=0_pid_output_statistics_laptop
# export USER_LOG_DIR_NAME=1_pid_output_statistics_desktop
# export USER_LOG_DIR_NAME=2_pid_output_statistics
# export PACKAGE_NAME=ct_follower_png

export USER_LOG_DIR_NAME=3_ppo_output_statistics
# export USER_LOG_DIR_NAME=4_manual_joy_runner_output_statistics
# export USER_LOG_DIR_NAME=5_manual_joy_runner_vr_output_statistics
export PACKAGE_NAME=ct_follower_rl

export CHERRY_THIN_PROJECT_PATH=/home/mr_robot/Desktop/cherry_thin
export PX4_AUTOPILOT_PATH=/home/mr_robot/Desktop/PX4-Autopilot

ulg_csv_output_dir="${CHERRY_THIN_PROJECT_PATH:?}/src/${PACKAGE_NAME:?}/output_analysis/01_collected_csv/${USER_LOG_DIR_NAME:?}/output_statistics"

ulg_dir="$ulg_csv_output_dir/px4-logs"

csv_dir="$ulg_csv_output_dir/px4-logs_csv"

rm -rf -- "$ulg_dir" "$csv_dir" &&
    mkdir -p -- "$ulg_dir" "$csv_dir" || exit 1

# go to px4 directory
cd $PX4_AUTOPILOT_PATH/build/px4_sitl_default

# display
echo "================================================== founded *.ulg"
find rootfs -type f -name '*.ulg' -printf '%T@ %p\n' | sort -nr | head

# display
echo "== Copy.. follower drone's *.ulg to cherry_thin \$ulg_dir project"
# copy flight log 
find rootfs -type f -name '*.ulg' -exec cp --parents {} "$ulg_dir/" \;

sleep 20
echo "=================================================== Copying Done"

# display
echo "============================ Deleting.... *.ulg in PX4-Autopilot"
find . -name "*.ulg" -type f -delete
echo "==================================================== Delete Done"
sleep 5

# display
echo "======================== Find *.ulg in PX4-Autopilot after delete"
find rootfs -type f -name '*.ulg' -printf '%T@ %p\n' | sort -nr | head
echo "============================================================ end"

# ulg to csv
# display
echo "======================================================== convert"
echo "======================================== converting ..... to csv"

cd "$CHERRY_THIN_PROJECT_PATH" || exit 1
if python3 src/scripts/ulg_to_csv_gui.py \
    "$ulg_dir/rootfs/2/log/*/" "$csv_dir"; then
    echo "============================================ Conversion complete"
    echo "------- You can copy this folder to your destination: ---------"
    echo "$csv_dir"
    ls "$csv_dir"
else
    status=$?
    case "$status" in
        1) echo "---------------- Error: The converter failed. -----------------" >&2 ;;
        3) echo "--- Cancelled: The GUI was closed without running Convert. ----" >&2 ;;
        4) echo "--- Error: No .ulg files were found in the selected source. ---" >&2 ;;
        *) echo "------- Error: The converter exited with status $status. ------" >&2 ;;
    esac
    (exit "$status")
fi

```
---

### $\color{cyan}{\text{ပြီးရင် flight log ကို delete လုပ်သင့်တယ်။}}$
```bash
export PX4_AUTOPILOT_PATH=/home/mr_robot/Desktop/PX4-Autopilot

# got to px4 directory
cd $PX4_AUTOPILOT_PATH/build/px4_sitl_default

# display
echo "================================================== before delete"
find rootfs -type f -name '*.ulg' -printf '%T@ %p\n' | sort -nr | head

# delete
find . -name "*.ulg" -type f -delete
sleep 6

# display
echo "=================================================== after delete"
find rootfs -type f -name '*.ulg' -printf '%T@ %p\n' | sort -nr | head
echo "============================================================ end"
```