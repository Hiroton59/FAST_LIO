#!/bin/bash
# 段階 4（監視とリセット）の試験．すべて 1 倍速，bag 2，map_level2．使い方: run_stage4.sh 出力dir
#  1. gtest：リセットで使う重力とバイアス（test_reset_state），初期姿勢と重力（test_gravity_init）
#  2. 外乱なし（nominal）：status，NDT の検査の値，姿勢の 1 スキャンごとの変化（閾値の根拠）
#  3. 外乱あり ×3：20 s で /fast_lio/initial_pose に +0.5 m・+15° の誤った姿勢を送る．歩行中のままリセット（reset.require_stationary:=false）．
#     検知，LOST，リセット，戻るまでの時間
#  3b. 同じ外乱を既定（reset.require_stationary:=true）で：静止するまで待ち，10 s で WARN を出すか
#  4. localization.stop_tf_on:=lost で 3 と同じ外乱．base_odom_node と go2_trajectory_tracker を動かし，止まるまでの時間
#  5. 既定値のまま：FAST-LIO（enable false，bag 1）の /Odometry と /cloud_registered が 5141bc5 と一致するか（OLD_REF があれば），
#     guidedog の分離型（mode 既定）
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose; OUT=${1:?出力dir}; mkdir -p $OUT
# 段階 5 のやり直しで localization.map_voxel の既定を 0 にした．この段階の結果（README）は旧既定 0.5 で得たので，0.5 に固定して走らせる
export MAP_VOXEL=0.5 PRE_ARGS="-p localization.map_voxel:=0.5"
echo "== 1. gtest"
/home/hurolab/slam_ws/build/fast_lio/test_reset_state 2>&1 | grep -E "static drift|PASSED|FAILED|OK \]"
/home/hurolab/slam_ws/build/fast_lio/test_gravity_init 2>&1 | grep -E "PASSED|FAILED"
echo "== 2. 外乱なし"
$HERE/run_fl4.sh $OUT nominal > /dev/null 2>&1
python3 $HERE/recovery_check.py $OUT/nominal_rec4.npz $OUT/nominal_rec4.npz 2>/dev/null | grep status
grep "検査：" $OUT/nominal.log | python3 -c "
import sys, re, numpy as np
a = np.array([[float(x) for x in re.search(r'一致率 ([\d.]+)，補正 ([\d.]+) m / ([\d.]+) deg（拘束の弱い方向 (\d+)），effct (\d+)，(\d+) 点，(\d+) ms', l).groups()] for l in sys.stdin])
print(f'検査 {len(a)} 回：一致率 {a[:,0].min():.3f}〜{a[:,0].max():.3f}，補正 最大 {a[:,1].max():.3f} m / {a[:,2].max():.2f} deg，拘束の弱い方向 最大 {int(a[:,3].max())}，処理 最大 {int(a[:,6].max())} ms')"
python3 - $OUT/nominal_rec4.npz 2>/dev/null <<'PY'
import sys, numpy as np
from scipy.spatial.transform import Rotation as R
d = np.load(sys.argv[1]); l = d['loc']; q = R.from_quat(l[:, 4:8])
print(f'localization/odom の 1 スキャンごとの変化 最大 {np.linalg.norm(np.diff(l[:, 1:4], axis=0), axis=1).max():.3f} m / '
      f'{np.degrees((q[1:] * q[:-1].inv()).magnitude()).max():.2f} deg，effct_feat_num 最小 {int(d["health"][:, 1].min())}')
PY
for n in inj1 inj2 inj3; do
  echo "== 3. 外乱あり $n"
  INJECT_T=20.0 $HERE/run_fl4.sh $OUT $n reset_require_stationary:=false > /dev/null 2>&1
  python3 $HERE/recovery_check.py $OUT/nominal_rec4.npz $OUT/${n}_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
  grep -E "リセット：|リセット失敗|reset: gravity from|reset: gravity check vs" $OUT/$n.log | sed 's/.*\]: //'
done
echo "== 3b. 既定（静止を待つ）"
INJECT_T=20.0 $HERE/run_fl4.sh $OUT injwait > /dev/null 2>&1
python3 $HERE/recovery_check.py $OUT/nominal_rec4.npz $OUT/injwait_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
grep -E "IMU が静止を示しません|リセット開始|リセット：|リセットしません" $OUT/injwait.log | sed 's/.*\]: //' | cut -c1-200
echo "== 4. stop_tf_on:=lost（歩行中のままリセット）"
INJECT_T=20.0 TRACKER_T=19.0 $HERE/run_fl4.sh $OUT tfstop stop_tf_on:=lost reset_require_stationary:=false > /dev/null 2>&1
python3 $HERE/tf_stop_check.py $OUT/tfstop_rec4.npz $OUT/tfstop.tracker.log $OUT/tfstop.tracker_start.log 2>/dev/null
echo "== 5. 既定値"
$IP/run_one.sh $OUT def "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 > /dev/null 2>&1
[ -n "$OLD_REF" ] && cmp $OLD_REF $OUT/def_odom.csv && echo "/Odometry：改修前と一致（$OLD_REF）"
[ -n "$OLD_CLOUD" ] && python3 -c "import numpy as np, sys; a, b = np.load('$OLD_CLOUD'), np.load('$OUT/def_cloud.npy'); print('/cloud_registered：', a.shape, b.shape, '一致' if np.array_equal(a, b) else '不一致')"
$IP/loc/run_loc.sh $OUT sep 1.0 -1.45 -0.05 -2.988 2>&1 | grep -E "初期位置合わせ|LOST"
