#!/bin/bash
# 段階 2 の試験（すべて 1 倍速，bag 2，外れ値を除いた地図）．使い方: run_stage2.sh 出力dir
#  1. 統合型の launch（FAST-LIO＋guidedog_localization の fastlio_prior_map）で初期化から走らせる
#  2. 初期位置が届く時刻によらないこと：WAITING_POSE の直後・1 秒後・3 秒後に /fast_lio/initial_pose で送る
#     判定（事前に決めた基準）：3 通りの軌跡の差が RMS 1 mm 以下
#  3. パラメータとトピックで同じ結果になること：localization.initial_pose と /fast_lio/initial_pose（直後）
#     判定（事前に決めた基準）：軌跡の差が RMS 1 mm 以下
#  4. 待っている間の動きの WARN が bag 2 の静止区間で出ないこと（各ログの motion warnings）
# 2・3 で与える姿勢は，1 を最初に走らせたときに guidedog_localization が送った姿勢（2026/12/14）を丸めたもの．
set -e
HERE=$(cd $(dirname $0); pwd); OUT=$1; mkdir -p $OUT
# 段階 5 のやり直しで localization.map_voxel の既定を 0 にした．この段階の結果（README）は旧既定 0.5 で得たので，0.5 に固定して走らせる
export MAP_VOXEL=0.5 PRE_ARGS="-p localization.map_voxel:=0.5"
B=/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202
M=$B/1/map_clean.pcd
POSE="[-1.4544,-0.0411,0.0013,-0.413,3.557,-171.420]"
FL=(-p localization.enable:=true -p localization.prior_map_path:=$M -p extrinsic.base_to_imu.enable:=true -p extrinsic.publish_static_tf:=true)
$HERE/run_fl_launch.sh $OUT L1 -1.45 -0.05 -2.988
export BAG=$B/2/raw_1202_2015
for D in 0.0 1.0 3.0; do
  $HERE/run_sender.sh $OUT T$D $D "$POSE" "${FL[@]}" -p stats.scan_log_path:=$OUT/T${D}_scans.txt
  grep -E "initial pose applied|while waiting|reference saved" $OUT/T$D.fastlio.log | sed 's/.*\]: //'
done
$(dirname $HERE)/init_pose/run_one.sh $OUT P "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 "${FL[@]}" \
  -p "localization.initial_pose:=$POSE" -p stats.scan_log_path:=$OUT/P_scans.txt
grep -E "initial pose applied|while waiting|reference saved" $OUT/P.fastlio.log | sed 's/.*\]: //'
echo "== 届く時刻（基準：直後）"; python3 $HERE/cmp_traj.py $OUT/T0.0_odom.csv $OUT/T1.0_odom.csv $OUT/T3.0_odom.csv
echo "== パラメータとトピック（基準：トピック，直後）"; python3 $HERE/cmp_traj.py $OUT/T0.0_odom.csv $OUT/P_odom.csv
echo "== 動きの WARN"; grep -c "IMU detects motion" $OUT/*.fastlio.log $OUT/L1.log || true
