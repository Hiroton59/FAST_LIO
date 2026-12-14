#!/bin/bash
# 段階 5（試験）．すべて 1 倍速，bag 2，map_level2．判定基準は README の「段階 5 の判定基準」（走らせる前に決めたもの）．
# 使い方: run_stage5.sh 出力dir
# 決定的であること：FAST-LIO 単体で localization.initial_pose を使う試験（3，8）は 2 回で RMS 1 mm 以下，
# NDT を通す試験（1，2，4，5，6）は 3 回走らせ，回どうしの差 RMS 0.05 m 以下．
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose; OUT=${1:?出力dir}; mkdir -p $OUT
# 段階 5 のやり直しで localization.map_voxel の既定を 0 にした．この段階の結果（README）は旧既定 0.5 で得たので，0.5 に固定して走らせる
export MAP_VOXEL=0.5 PRE_ARGS="-p localization.map_voxel:=0.5"
B=/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202
M2=$B/1/map_level2.pcd
E="python3 $HERE/stage5_eval.py"
# guidedog が map_level2 で送る初期位置（段階 4 の後の確認の値．FAST-LIO 単体の試験はこれを localization.initial_pose で与える）
P0="-1.4396,-0.0406,0.0465,-0.499,1.754,-171.357"
FL=(-p localization.enable:=true -p extrinsic.base_to_imu.enable:=true -p extrinsic.publish_static_tf:=true -p localization.prior_map_path:=$M2)
export BAG=$B/2/raw_1202_2015
python3 $HERE/crop_map.py $M2 $B/1/map_level2_nowall.pcd box -7.5 0.5 3.55 4.3 2>/dev/null
python3 $HERE/crop_map.py $M2 $B/1/map_level2_half.pcd xgt -0.47 2>/dev/null

echo "== 9. gtest"
/home/hurolab/slam_ws/build/fast_lio/test_reset_state 2>&1 | grep -E "static drift|PASSED|FAILED"

echo "== 1・2・7：統合型 ×3，分離型 ×3"
for i in 1 2 3; do $HERE/run_fl4.sh $OUT nom$i > /dev/null 2>&1; done
for i in 1 2 3; do MAP=$M2 $IP/loc/run_loc.sh $OUT sep$i 1.0 -1.45 -0.05 -2.988 2>&1 | grep -E "LOST"; done
echo "-- 1. 分離型（sep1）との比較"; $E sep $OUT/sep1.json $OUT/nom1_rec4.npz $OUT/nom2_rec4.npz $OUT/nom3_rec4.npz 2>/dev/null
echo "-- 統合型の回どうし"; $E runs $OUT/nom1_rec4.npz $OUT/nom2_rec4.npz $OUT/nom3_rec4.npz 2>/dev/null
echo "-- 2. 初期化"; $E init $OUT/nom1.log $OUT/nom2.log $OUT/nom3.log
for i in 1 2 3; do $E status $OUT/nom${i}_rec4.npz 2>/dev/null | tr '\n' ' '; echo; done
echo "-- 7. 静止中の揺れ"; $E static $OUT/nom1_rec4.npz $OUT/nom2_rec4.npz $OUT/nom3_rec4.npz 2>/dev/null

echo "== 3. 収束範囲（FAST-LIO 単体，localization.initial_pose をずらす）"
for n in c_ref c_ref2; do $IP/run_one.sh $OUT $n "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 "${FL[@]}" -p "localization.initial_pose:=[$P0]" > /dev/null 2>&1; done
$E csvruns $OUT/c_ref_odom.csv $OUT/c_ref2_odom.csv 2>/dev/null
CASES=""
for c in "d0.25 0.25 0" "d0.5 0.5 0" "d1.0 1.0 0" "d2.0 2.0 0" "y10 0 10" "y20 0 20" "y30 0 30" "y45 0 45" "y90 0 90"; do
  set -- $c
  P=$(python3 -c "
import math; x,y,z,r,p,yw=[$P0]; a=math.radians(yw)
print(f'{x+$2*math.cos(a):.4f},{y+$2*math.sin(a):.4f},{z},{r},{p},{yw+$3:.3f}')")
  $IP/run_one.sh $OUT c_$1 "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 "${FL[@]}" -p "localization.initial_pose:=[$P]" > /dev/null 2>&1
  CASES="$CASES $OUT/c_$1_odom.csv"
done
$E conv $OUT/c_ref_odom.csv $CASES 2>/dev/null

echo "== 4a. 歩行中のリセット（reset.require_stationary:=false，20 s に +0.5 m・+15°，stop_tf_on:=degraded）"
for i in 1 2 3; do
  INJECT_T=20.0 $HERE/run_fl4.sh $OUT a$i reset_require_stationary:=false stop_tf_on:=degraded > /dev/null 2>&1
  echo "-- a$i"; python3 $HERE/recovery_check.py $OUT/nom1_rec4.npz $OUT/a${i}_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
  grep -E "status .*→|リセット開始|リセット：|reset \+5|reset: gravity check vs" $OUT/a$i.log | sed 's/.*\]: //' | cut -c1-220
done
$E runs $OUT/a1_rec4.npz $OUT/a2_rec4.npz $OUT/a3_rec4.npz 2>/dev/null

echo "== 4b. 静止中のリセット（既定，6 s に +0.5 m・+15°，stop_tf_on:=degraded）"
for i in 1 2 3; do
  INJECT_T=6.0 $HERE/run_fl4.sh $OUT b$i stop_tf_on:=degraded > /dev/null 2>&1
  echo "-- b$i"; python3 $HERE/recovery_check.py $OUT/nom1_rec4.npz $OUT/b${i}_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
  grep -E "status .*→|跳び|リセット開始|リセット：|reset: gravity check|initial pose applied \(reset\)" $OUT/b$i.log | sed 's/.*\]: //' | cut -c1-220
done
$E runs $OUT/b1_rec4.npz $OUT/b2_rec4.npz $OUT/b3_rec4.npz 2>/dev/null

echo "== 4b 追加の測定（判定しない）：6 s に +1.5 m・+60°"
for i in 1 2 3; do
  INJECT_T=6.0 INJECT_DX=1.5 INJECT_DYAW=60.0 $HERE/run_fl4.sh $OUT bx$i stop_tf_on:=degraded > /dev/null 2>&1
  echo "-- bx$i"; python3 $HERE/recovery_check.py $OUT/nom1_rec4.npz $OUT/bx${i}_rec4.npz 2>/dev/null | grep -vE "^ +[0-9]"
  grep -E "status .*→|リセット開始|リセットの位置合わせ|リセット：|reset: gravity check|initial pose applied \(reset\)|reset \+5" $OUT/bx$i.log | sed 's/.*\]: //' | cut -c1-220
done
$E runs $OUT/bx1_rec4.npz $OUT/bx2_rec4.npz $OUT/bx3_rec4.npz 2>/dev/null

echo "== 5. 壁を消す（map_level2_nowall：x −7.5〜0.5，y 3.55〜4.3 の点を除く）"
for i in 1 2 3; do
  MAP=$B/1/map_level2_nowall.pcd $HERE/run_fl4.sh $OUT w$i > /dev/null 2>&1
  echo "-- w$i"; python3 $HERE/recovery_check.py $OUT/nom1_rec4.npz $OUT/w${i}_rec4.npz 2>/dev/null | grep -E "status|誤差|最後の 10"
  $E init $OUT/w$i.log
done
$E runs $OUT/w1_rec4.npz $OUT/w2_rec4.npz $OUT/w3_rec4.npz 2>/dev/null

echo "== 6. 地図を半分に切る（map_level2_half：x > −0.47 の点を除く）"
for i in 1 2 3; do
  MAP=$B/1/map_level2_half.pcd $HERE/run_fl4.sh $OUT h$i > /dev/null 2>&1
  echo "-- h$i"; $E init $OUT/h$i.log; $E status $OUT/h${i}_rec4.npz 2>/dev/null; $E region $OUT/h${i}_rec4.npz -0.47 2>/dev/null
  grep -E "status .*→|LOST：|リセット開始|リセット：|リセットしません|静止を示しません" $OUT/h$i.log | sed 's/.*\]: //' | cut -c1-200
done
$E runs $OUT/h1_rec4.npz $OUT/h2_rec4.npz $OUT/h3_rec4.npz 2>/dev/null

echo "== 6 追加の測定（判定しない）：x > 1.0 の点を除く（x > −0.47 では初期化が一致率 0.74 で失敗したため）"
python3 $HERE/crop_map.py $M2 $B/1/map_level2_cut1.pcd xgt 1.0 2>/dev/null
for i in 1 2 3; do
  MAP=$B/1/map_level2_cut1.pcd $HERE/run_fl4.sh $OUT hx$i > /dev/null 2>&1
  echo "-- hx$i"; $E init $OUT/hx$i.log; $E status $OUT/hx${i}_rec4.npz 2>/dev/null; $E region $OUT/hx${i}_rec4.npz 1.0 2>/dev/null
  grep -E "status .*→|LOST：|リセット開始|リセット：|リセットしません|静止を示しません" $OUT/hx$i.log | sed 's/.*\]: //' | cut -c1-200
done
$E runs $OUT/hx1_rec4.npz $OUT/hx2_rec4.npz $OUT/hx3_rec4.npz 2>/dev/null

echo "== 8. 処理時間"
$IP/run_one.sh $OUT t_orig "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 -p stats.scan_log_path:=$OUT/t_orig_scans.txt > /dev/null 2>&1
for V in 0.5 0.0; do for k in 1 2; do
  $IP/run_one.sh $OUT t_v${V}_$k "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 "${FL[@]}" -p "localization.initial_pose:=[$P0]" \
    -p localization.map_voxel:=$V -p stats.scan_log_path:=$OUT/t_v${V}_${k}_scans.txt > /dev/null 2>&1
done; $E csvruns $OUT/t_v${V}_1_odom.csv $OUT/t_v${V}_2_odom.csv 2>/dev/null; done
$E time $OUT/t_orig_scans.txt $OUT/t_v0.5_1_scans.txt $OUT/t_v0.5_2_scans.txt $OUT/t_v0.0_1_scans.txt $OUT/t_v0.0_2_scans.txt
grep -h "prior map" $OUT/t_v0.5_1.fastlio.log $OUT/t_v0.0_1.fastlio.log | sed 's/.*\]: //'
