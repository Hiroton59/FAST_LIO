#!/bin/bash
# slam.launch.py の既定（localization_mode:=mapping）が，変更前（guide_dog_robot の main）の slam.launch.py と同じものを起動するか．
# 両方を起動し（ドメイン 88，ROS_LOCALHOST_ONLY=1，DISPLAY なし），8 s 後の子プロセスのコマンド行
# （launch が作る /tmp/launch_params_* はその中身に置き換える）を比べて止める．
# 使い方: check_slam_mapping.sh 出力dir
OUT=${1:?出力dir}; mkdir -p $OUT
R=/home/hurolab/go2_mpc_ws/src/guide_dog_robot
git -C $R show main:guidedog_bringup/launch/slam.launch.py > $OUT/slam_old.launch.py
cp $R/guidedog_bringup/launch/slam.launch.py $OUT/slam_new.launch.py
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash; source /home/hurolab/livox_ws/install/setup.bash
source ${GO2ODOM:-/tmp/claude-1000/s/608590407479/scratchpad/go2odom/install}/setup.bash
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1; unset DISPLAY WAYLAND_DISPLAY
for v in old new; do
  setsid ros2 launch $OUT/slam_$v.launch.py > $OUT/$v.log 2>&1 &
  LP=$!; sleep 8
  python3 - $LP > $OUT/$v.procs <<'PY'
import os, re, sys
def kids(p):
    out = []
    for q in os.listdir('/proc'):
        if q.isdigit():
            try:
                if open(f'/proc/{q}/stat').read().split(') ')[1].split()[1] == str(p):
                    out += [int(q)] + kids(int(q))
            except Exception:
                pass
    return out
for k in kids(int(sys.argv[1])):
    try:
        a = open(f'/proc/{k}/cmdline').read().split('\0')
    except Exception:
        continue
    a = [os.path.basename(a[0])] + a[1:]
    for i, x in enumerate(a):
        if re.match(r'/tmp/launch_params_', x):
            a[i] = 'PARAMS{' + open(x).read().replace('\n', ' ') + '}'
    print(' '.join(a).strip())
PY
  sort -o $OUT/$v.procs $OUT/$v.procs
  kill -TERM -- -$LP 2>/dev/null; sleep 3; kill -9 -- -$LP 2>/dev/null; wait $LP 2>/dev/null
done
echo "-- 変更前の子プロセス"; cat $OUT/old.procs
diff $OUT/old.procs $OUT/new.procs && echo "mapping：変更前と同じ子プロセス・同じ引数"
grep -h "process started\|process has died\|ERROR" $OUT/old.log | sed -E 's/pid \[?[0-9]+\]?/pid/; s/\[[0-9]{10}\.[0-9]+\]/[時刻]/' | sort > $OUT/old.started
grep -h "process started\|process has died\|ERROR" $OUT/new.log | sed -E 's/pid \[?[0-9]+\]?/pid/; s/\[[0-9]{10}\.[0-9]+\]/[時刻]/' | sort > $OUT/new.started
diff $OUT/old.started $OUT/new.started && echo "launch のログの起動・終了の行も同じ"; cat $OUT/new.started
