#!/bin/bash
# 段階 1 の試験（すべて 1 倍速）．使い方: run_stage1.sh 出力dir
#  1. bag 1 の既存の地図のメタデータ map.yaml を作り，外れ値を除いた map_clean.pcd/.yaml を作る（元の地図は上書きしない）
#  2. 分離型（FAST-LIO＋guidedog_localization）で bag 2 を走らせ，比べる基準にする
#  3. 統合型（localization.enable）で bag 2 を走らせる．map_voxel 0.5 と 0（間引かない）
#  4. 既定（enable false）で bag 1 を走らせる（改修前との比較は README の手順で）
#  5. 地図作成モードの map_save で .yaml が出て，prepare_map が map 座標系に直すこと
# 走らせる前に前回のノードが残っていないかを各スクリプトが確かめる．
set -e
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose; OUT=$1; mkdir -p $OUT
B=/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202
python3 $HERE/make_map_meta.py $B/1/raw_1202_2012 $B/1/map.yaml
python3 $HERE/clean_map.py $B/1/map.pcd $B/1/map_clean.pcd
$IP/loc/run_loc.sh $OUT sep 1.0 -1.45 -0.05 -2.988
# bag 2 の正しい姿勢 base_link (-1.45, -0.05, yaw -2.988 rad)．roll・pitch は 0
# 段階 1 のときは mapping.init_pos・init_rpy_deg に map→IMU (-1.7421, -0.1188, 0.0545)，(0, 15, -171.1998)° を入れていた．
# 段階 2 から地図固定モードでは mapping.init_pos を使えないので，同じ姿勢を localization.initial_pose と base_to_imu で与える．
for V in 0.5 0.0; do
  BAG=$B/2/raw_1202_2015 $IP/run_one.sh $OUT loc_v$V "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 \
    -p extrinsic.base_to_imu.enable:=true -p "localization.initial_pose:=[-1.45,-0.05,0.0,0.0,0.0,-171.19977508606127]" \
    -p localization.enable:=true -p localization.prior_map_path:=$B/1/map_clean.pcd -p localization.map_voxel:=$V \
    -p pcd_save.pcd_save_en:=true -p publish.map_en:=true     # 後の 2 つは強制的に無効になること（WARN）を見るため
  grep -E "frames|forced|prior map" $OUT/loc_v$V.fastlio.log | sed 's/.*\]: //'
done
python3 $HERE/cmp_sep.py $OUT/sep.json $OUT/loc_v0.5_odom.csv $OUT/loc_v0.0_odom.csv
$IP/run_one.sh $OUT def_new "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0
[ -n "$OLD_REF" ] && cmp $OLD_REF $OUT/def_new_odom.csv && echo "既定：改修前と一致（$OLD_REF）"
$IP/run_map.sh $OUT M1
cat $OUT/M1_test.yaml $OUT/M1_map.yaml
