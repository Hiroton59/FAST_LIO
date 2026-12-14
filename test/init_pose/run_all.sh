#!/bin/bash
# 初期姿勢の試験を全部流して判定する（全部で約 75 分）．使い方: run_all.sh [出力dir]
# 自己位置推定の改修前の条件も流すときは PRE_WS=改修前の FAST-LIO をビルドしたワークスペース を付ける．
HERE=$(cd $(dirname $0); pwd); OUT=${1:-/tmp/init_pose_test}
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
# 下の前回までの試験は，既定値を変える前（extrinsic_est_en: true，IMU キュー 10）の結果を再現するため，その値で走らせる
export PRE_ARGS="-p mapping.extrinsic_est_en:=true -p common.imu_queue_depth:=10"
T="[0.2992,0.0233,0.0545]"                      # 地図作成時の静的 TF map→camera_init の並進
P=$(python3 -c "import math;print(repr(0.2618*180/math.pi))")   # 同じく pitch 0.2618 rad
R=$HERE/run_one.sh
$R $OUT c1_old_a "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true      # 1. 従来方式
$R $OUT c1_old_b "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true      #    再現性の確認
$R $OUT c2_new_a "$T" "[0.0,$P,0.0]" true                  # 2. 新方式
$R $OUT c2_new_b "$T" "[0.0,$P,0.0]" true
$R $OUT c3_p00 "$T" "[0.0,0.0,0.0]" true                   # 3. 誤った角度
$R $OUT c3_p30 "$T" "[0.0,30.0,0.0]" true
$R $OUT c4_nograv "$T" "[0.0,$P,0.0]" false                # 重力を回さない誤実装
$R $OUT n1_shift1um "[0.000001,0.0,0.0]" "[0.0,0.0,0.0]" true   # 推定に影響しないはずの微小な摂動
$R $OUT n2_shift25cm "[0.25,0.0,0.0]" "[0.0,0.0,0.0]" true
$R $OUT n3_pitch1e4 "$T" "[0.0,$(python3 -c "print(repr($P+1e-4))"),0.0]" true
python3 $HERE/analyze.py $OUT

# ---- 追加の試験（2026/12/14 午後，README の「追加の試験」）----
# gtest：初期姿勢を与えたときに重力も回しているか（項目 4）
/home/hurolab/slam_ws/build/fast_lio/test_gravity_init
# 項目 1：1 倍速，4 条件 × 3 回（約 15 分）
Z="[0.0,0.0,0.0]"
for i in 1 2 3; do
  $R $OUT/item1 d_default_$i  $Z $Z true 1.0
  $R $OUT/item1 d_nomap_$i    $Z $Z true 1.0 -p publish.map_en:=false
  $R $OUT/item1 d_q200_$i     $Z $Z true 1.0 -p common.imu_queue_depth:=200
  $R $OUT/item1 d_nomapq200_$i $Z $Z true 1.0 -p publish.map_en:=false -p common.imu_queue_depth:=200
done
python3 $HERE/item1_analyze.py $OUT/item1
# 項目 3・4：座標系を回す（pitch 15°，z 軸まわり 15°・45°），extrinsic_est_en: true／false（約 9 分）
F="-p mapping.extrinsic_est_en:=false"
$R $OUT/item3 i3_none_t "$Z" "$Z" true 1.0
$R $OUT/item3 i3_p15_t  "$T" "[0.0,$P,0.0]" true 1.0
$R $OUT/item3 i3_y15_t  "$Z" "[0.0,0.0,15.0]" true 1.0
$R $OUT/item3 i3_y45_t  "$Z" "[0.0,0.0,45.0]" true 1.0
$R $OUT/item3 i3_none_f "$Z" "$Z" true 1.0 $F
$R $OUT/item3 i3_p15_f  "$T" "[0.0,$P,0.0]" true 1.0 $F
$R $OUT/item3 i3_y15_f  "$Z" "[0.0,0.0,15.0]" true 1.0 $F
python3 $HERE/item34_analyze.py $OUT/item3
# 項目 2：自己位置推定（bag 2 を bag 1 の地図で）．正しい初期位置と (0, 0, 0)（約 12 分）
L=$HERE/loc/run_loc.sh; I="-1.45 -0.05 -2.988"
if [ -n "$PRE_WS" ]; then
  $L $OUT/loc L1_pre_1x  1.0 $I
  $L $OUT/loc L2_pre_05x 0.5 $I
fi
PRE_WS= $L $OUT/loc L3_post_1x  1.0 $I
PRE_WS= $L $OUT/loc L4_post_05x 0.5 $I
PRE_WS= $L $OUT/loc L5_post_05x_init0 0.5 0.0 0.0 0.0
python3 $HERE/loc/loc_analyze.py $OUT/loc $(cd $OUT/loc; ls *.json | sed 's/.json//')
# 項目 2：初期化の曖昧さ（yaw を 8 方向から始めた NDT の一致率，1 位と 2 位の差と比）
$HERE/loc/run_ambiguity.sh $OUT/amb
unset PRE_ARGS   # ここからは新しい既定値（extrinsic_est_en: false，キュー 200）
# ---- 既定値の変更の確認（2026/12/14 夕方，README の「既定値の変更」）----
# bag 1 で地図を作り（extrinsic_est_en: true／false），bag 2 をその地図と既存の地図にかける
TCFG=$OUT/mid360_ext_true.yaml
sed 's|extrinsic_est_en:  false|extrinsic_est_en:  true |' $(ros2 pkg prefix fast_lio)/share/fast_lio/config/mid360.yaml > $TCFG
$HERE/run_map.sh $OUT/verify/map M_t -p mapping.extrinsic_est_en:=true
$HERE/run_map.sh $OUT/verify/map M_f
FLCFG=$TCFG $L $OUT/verify/loc V1_exist_true 1.0 $I
$L $OUT/verify/loc V2_exist_false 1.0 $I
$L $OUT/verify/loc V3_exist_false_init0 1.0 0.0 0.0 0.0
MAP=$OUT/verify/map/M_t_map.pcd FLCFG=$TCFG $L $OUT/verify/loc P_t 1.0 $I
MAP=$OUT/verify/map/M_f_map.pcd $L $OUT/verify/loc P_f 1.0 $I
MAP=$OUT/verify/map/M_f_map.pcd $L $OUT/verify/loc P_f_init0 1.0 0.0 0.0 0.0
# init_min_margin を 0.5 にして，差が足りないときに推定を始めないことを確かめる
sed 's|      init_min_margin: 0.1 |      init_min_margin: 0.5 |' \
  $(ros2 pkg prefix guidedog_localization)/share/guidedog_localization/config/params.yaml > $OUT/params_margin05.yaml
LOCCFG=$OUT/params_margin05.yaml $L $OUT/verify/loc W_margin05 1.0 $I
python3 $HERE/loc/loc_analyze.py $OUT/verify/loc V1_exist_true V2_exist_false V3_exist_false_init0 P_t P_f P_f_init0
