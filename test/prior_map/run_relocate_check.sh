#!/bin/bash
# guidedog_localization を guide_dog_robot（go2_mpc_ws）に移し，bag を $GUIDEDOG_DATA に移した後に，
# 段階 5 のやり直しの試験 1（分離型との比較）と 4b（静止中のリセット）が移す前と同じ結果になるか．判定基準は README の 5c-1．
# 使い方: run_relocate_check.sh 出力dir 移す前の出力dir（run_stage5b.sh の出力） [only1]   （only1：試験 1 だけ）
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose; OUT=${1:?出力dir}; PRE=${2:?移す前の stage5b の出力dir}; mkdir -p $OUT
unset MAP_VOXEL PRE_ARGS
source $HERE/../guidedog_env.sh
B=$GUIDEDOG_DATA/bag/20261202; M2=$B/1/map_level2.pcd
E="python3 $HERE/stage5_eval.py"
echo "使うパッケージ：guidedog_localization $(ros2 pkg prefix guidedog_localization)，fast_lio $(ros2 pkg prefix fast_lio)，bag $B"
echo "== 1. 統合型 ×2，分離型 ×1"
for i in 1 2; do $HERE/run_fl4.sh $OUT n$i stop_tf_on:=degraded > /dev/null 2>&1; done
MAP=$M2 $IP/loc/run_loc.sh $OUT sep1 1.0 -1.45 -0.05 -2.988 2>&1 | grep -E "LOST"
echo "-- 分離型との比較（移した後）"; $E sep $OUT/sep1.json $OUT/n1_rec4.npz $OUT/n2_rec4.npz 2>/dev/null
echo "-- 分離型との比較（移す前）"; $E sep $PRE/sep1.json $PRE/n1_rec4.npz $PRE/n2_rec4.npz 2>/dev/null
echo "-- 統合型：移す前の n1・n2 との差"; for i in 1 2; do $E runs $PRE/n1_rec4.npz $OUT/n${i}_rec4.npz 2>/dev/null; $E runs $PRE/n2_rec4.npz $OUT/n${i}_rec4.npz 2>/dev/null; done
echo "-- 分離型：移す前の sep1 との差"; python3 - $PRE/sep1.json $OUT/sep1.json <<'PY'
import json, sys, numpy as np
a, b = (np.array(json.load(open(f))['loc']) for f in sys.argv[1:])
ia = {round(t, 3): i for i, t in enumerate(a[:, 0])}
ii = [(ia[round(t, 3)], j) for j, t in enumerate(b[:, 0]) if round(t, 3) in ia]
i, j = np.array(ii).T; d = np.linalg.norm(a[i, 1:3] - b[j, 1:3], axis=1)
print(f'共通 {len(d)} 個，xy の差 RMS {np.sqrt((d ** 2).mean()) * 1000:.3f} mm，最大 {d.max() * 1000:.3f} mm')
PY
$E init $OUT/n1.log $OUT/n2.log
[ "$3" = "only1" ] && exit 0
for d in "1.0 30.0 d1" "1.5 60.0 d2"; do set -- $d
  echo "== 4b. 静止中のリセット（6 s に +$1 m・+$2°）×2"
  for i in 1 2; do
    INJECT_T=6.0 INJECT_DX=$1 INJECT_DYAW=$2 $HERE/run_fl4.sh $OUT b$3_$i stop_tf_on:=degraded > /dev/null 2>&1
    echo "-- b$3_$i"; python3 $HERE/recovery_check.py $OUT/n1_rec4.npz $OUT/b$3_${i}_rec4.npz 2>/dev/null | grep -E "status|initial_pose|以降ずっと|終わりまで"
    grep -E "リセット開始|reset: gravity check vs" $OUT/b$3_$i.log | sed 's/.*\]: //' | cut -c1-120
    for k in 1 2 3; do $E runs $PRE/b$3_${k}_rec4.npz $OUT/b$3_${i}_rec4.npz 2>/dev/null; done
  done
done
