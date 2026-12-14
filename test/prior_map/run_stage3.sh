#!/bin/bash
# 段階 3 の試験（すべて 1 倍速）．使い方: run_stage3.sh 出力dir
#  0. 地図を重力で水平にする（map_clean → map_level）．床と天井の法線を測る（判定：z 軸から 0.3° 以内）
#  1. 統合型の launch を map_level で走らせる（roll・pitch の検査，基準値の重力，twist，共分散，health）
#     twist の判定（事前に決めた基準）：|yaw の角速度| ≥ 0.3 rad/s の区間で，レバーアームの補正ありのほうが補正なしより
#     姿勢の差分との差の RMS が小さいこと
#  2. (x, y, yaw) だけを与え，roll・pitch を加速度計から決める（localization.tilt_from_imu）．
#     判定（事前に決めた基準）：map_level で加速度のバイアスが 0.05 m/s² 未満，重力の差が 1° 未満
#     比べるため：map_level で roll・pitch を 0 として与える，map_clean で tilt_from_imu
#  3. 地図作成モードで保存するときに水平にする（pcd_save.level_with_gravity）．bag 1，base_to_imu.enable
#  4. 既定（enable false）で bag 1 を走らせる（改修前との比較は OLD_REF= で）
set -e
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose; OUT=$1; mkdir -p $OUT
# 段階 5 のやり直しで localization.map_voxel の既定を 0 にした．この段階の結果（README）は旧既定 0.5 で得たので，0.5 に固定して走らせる
export MAP_VOXEL=0.5 PRE_ARGS="-p localization.map_voxel:=0.5"
B=/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202
python3 $HERE/level_map.py $B/1/map_clean.pcd $B/1/map_level.pcd
python3 $HERE/plane_normals.py $B/1/map_clean.pcd $B/1/map_level.pcd
MAP=$B/1/map_level.pcd $HERE/run_fl_launch.sh $OUT L_level -1.45 -0.05 -2.988
python3 $HERE/twist_check.py $OUT/L_level_rec3.npz
export BAG=$B/2/raw_1202_2015
FL=(-p localization.enable:=true -p extrinsic.base_to_imu.enable:=true -p extrinsic.publish_static_tf:=true)
# 与える (x, y, yaw) は 1 を最初に走らせたときに guidedog_localization が送った値（2026/12/14）．roll・pitch は 0
$HERE/run_sender.sh $OUT TI_level 0.0 "[-1.4368,-0.0415,0.0587,0.0,0.0,-171.327]" "${FL[@]}" \
  -p localization.prior_map_path:=$B/1/map_level.pcd -p localization.tilt_from_imu:=true
$HERE/run_sender.sh $OUT Z_level 0.0 "[-1.4368,-0.0415,0.0587,0.0,0.0,-171.327]" "${FL[@]}" \
  -p localization.prior_map_path:=$B/1/map_level.pcd
$HERE/run_sender.sh $OUT TI_clean 0.0 "[-1.4544,-0.0411,0.0013,0.0,0.0,-171.420]" "${FL[@]}" \
  -p localization.prior_map_path:=$B/1/map_clean.pcd -p localization.tilt_from_imu:=true
for n in TI_level Z_level TI_clean; do echo "== $n"; grep -E "tilt_from_imu:|initial pose applied|reference saved" $OUT/$n.fastlio.log | sed 's/.*\]: //'; done
unset BAG
PREP_TF="0 0 0 0 0 0" $IP/run_map.sh $OUT ML -p extrinsic.base_to_imu.enable:=true -p pcd_save.level_with_gravity:=true
grep gravity_direction: $OUT/ML_map.yaml; python3 $HERE/plane_normals.py $OUT/ML_map.pcd
$IP/run_one.sh $OUT def "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0
[ -n "$OLD_REF" ] && cmp $OLD_REF $OUT/def_odom.csv && echo "既定：改修前と一致（$OLD_REF）"
true
