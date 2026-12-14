#!/bin/bash
# 段階 5 のやり直し（4a・4b・6，map_voxel の既定）．判定基準は README の「5b-2. 判定基準」（走らせる前に決めたもの）．
# すべて 1 倍速，bag 2，map_level2，stop_tf_on:=degraded，localization.map_voxel は新しい既定（0）．
# 使い方: run_stage5b.sh 出力dir    （OLD_REF・OLD_CLOUD：改修前（5141bc5）の地図作成モードの /Odometry の csv と /cloud_registered の npy）
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose; OUT=${1:?出力dir}; mkdir -p $OUT
unset MAP_VOXEL PRE_ARGS
B=/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202
M2=$B/1/map_level2.pcd
E="python3 $HERE/stage5_eval.py"
SC=/tmp/claude-1000/s/608590407479/scratchpad
OLD_REF=${OLD_REF:-$SC/stage1/def_old_odom.csv}; OLD_CLOUD=${OLD_CLOUD:-$SC/stage1/def_old_cloud.npy}
DIST=("1.0 30.0 d1" "1.5 60.0 d2")   # 外乱：x 方向 [m]，yaw [deg]，名前

echo "== map_voxel の既定（0）で地図作成モード（enable false，bag 1）が改修前と同じか"
$IP/run_one.sh $OUT def "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 > /dev/null 2>&1
cmp $OLD_REF $OUT/def_odom.csv && echo "/Odometry：改修前と一致（$OLD_REF）"
python3 -c "import numpy as np; a, b = np.load('$OLD_CLOUD'), np.load('$OUT/def_cloud.npy'); print('/cloud_registered：', a.shape, b.shape, '一致' if np.array_equal(a, b) else '不一致')"

echo "== 外乱なし ×3（正しい姿勢の基準 n1．map_voxel 0）"
for i in 1 2 3; do $HERE/run_fl4.sh $OUT n$i stop_tf_on:=degraded > /dev/null 2>&1; done
grep -h "prior map" $OUT/n1.log | sed 's/.*\]: //' | head -2
$E runs $OUT/n1_rec4.npz $OUT/n2_rec4.npz $OUT/n3_rec4.npz 2>/dev/null
$E init $OUT/n1.log $OUT/n2.log $OUT/n3.log
for i in 1 2 3; do $E status $OUT/n${i}_rec4.npz 2>/dev/null | tr '\n' ' '; echo; done
echo "-- 分離型との比較（測定のみ）"
MAP=$M2 $IP/loc/run_loc.sh $OUT sep1 1.0 -1.45 -0.05 -2.988 2>&1 | grep -E "LOST"
$E sep $OUT/sep1.json $OUT/n1_rec4.npz 2>/dev/null

for d in "${DIST[@]}"; do set -- $d
  echo "== 4a. 歩行中のリセット（reset.require_stationary:=false，20 s に +$1 m・+$2°）"
  for i in 1 2 3; do
    INJECT_T=20.0 INJECT_DX=$1 INJECT_DYAW=$2 $HERE/run_fl4.sh $OUT a$3_$i reset_require_stationary:=false stop_tf_on:=degraded > /dev/null 2>&1
    echo "-- a$3_$i"; python3 $HERE/recovery_check.py $OUT/n1_rec4.npz $OUT/a$3_${i}_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
    grep -E "status .*→|リセット開始|リセット：|リセットの位置合わせ|reset \+5|reset: gravity check vs|initial pose applied \(reset\)" $OUT/a$3_$i.log | sed 's/.*\]: //' | cut -c1-240
  done
  echo "-- 4a の決定性（+$1 m・+$2°）"
  $E runs2 $OUT/n1_rec4.npz $OUT/a$3_1_rec4.npz $OUT/a$3_2_rec4.npz $OUT/a$3_3_rec4.npz 2>/dev/null
done

for d in "${DIST[@]}"; do set -- $d
  echo "== 4b. 静止中のリセット（既定 reset.require_stationary:=true，6 s に +$1 m・+$2°）"
  for i in 1 2 3; do
    INJECT_T=6.0 INJECT_DX=$1 INJECT_DYAW=$2 $HERE/run_fl4.sh $OUT b$3_$i stop_tf_on:=degraded > /dev/null 2>&1
    echo "-- b$3_$i"; python3 $HERE/recovery_check.py $OUT/n1_rec4.npz $OUT/b$3_${i}_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
    grep -E "status .*→|リセット開始|リセット：|リセットの位置合わせ|reset: gravity check|initial pose applied \(reset\)|reset \+5" $OUT/b$3_$i.log | sed 's/.*\]: //' | cut -c1-240
  done
  $E runs $OUT/b$3_1_rec4.npz $OUT/b$3_2_rec4.npz $OUT/b$3_3_rec4.npz 2>/dev/null
done

echo "== 6. 周回の途中だけを地図から消す（map_level2_ne：x > 0.5 かつ y > 0.5 の点を除く．reset.require_stationary:=false）"
python3 $HERE/crop_map.py $M2 $B/1/map_level2_ne.pcd box 0.5 1000 0.5 1000 2>/dev/null
for i in 1 2 3; do
  MAP=$B/1/map_level2_ne.pcd $HERE/run_fl4.sh $OUT e$i reset_require_stationary:=false stop_tf_on:=degraded > /dev/null 2>&1
  echo "-- e$i"; $E init $OUT/e$i.log; $E box $OUT/n1_rec4.npz 0.5 0.5 2>/dev/null | head -1; $E box $OUT/e${i}_rec4.npz 0.5 0.5 2>/dev/null
  python3 $HERE/recovery_check.py $OUT/n1_rec4.npz $OUT/e${i}_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
  grep -E "status .*→|LOST：|リセット開始|リセット：|リセットの位置合わせ|リセットしません|reset \+5" $OUT/e$i.log | sed 's/.*\]: //' | cut -c1-240
done
$E runs $OUT/e1_rec4.npz $OUT/e2_rec4.npz $OUT/e3_rec4.npz 2>/dev/null
