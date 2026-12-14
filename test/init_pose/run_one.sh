#!/bin/bash
# 1 回の地図作成走行：FAST-LIO（初期状態を指定）＋記録ノード＋bag 再生．
# 使い方: run_one.sh 出力dir 名前 "init_pos" "init_rpy_deg" rotate_grav(true/false) [rate] [追加の -p 引数...]
#   例: run_one.sh /tmp/x c5 "[0,0,0]" "[0,0,15]" true 0.5 -p mapping.extrinsic_est_en:=false
# 既定では bag を 0.5 倍速で流す．同じ設定なら 2 回の結果は完全に一致する（項目 1 で 1 倍速でも一致することを確かめた）．
# 終了時に FAST-LIO が出す [stats] 行（受信数，処理時間，地図の送出時間）は 名前.fastlio.log に残る．
# FAST-LIO が毎スキャン書く Log/mat_pre.txt（外部パラメータ，重力など）を 名前_mat_pre.txt に写す．
HERE=$(cd $(dirname $0); pwd)
OUT=$1; NAME=$2; POS=$3; RPY=$4; RG=$5; RATE=${6:-0.5}
# 環境変数 PRE_ARGS の -p 引数を追加の引数の前に入れる（後に書いた -p が優先される）
if [ $# -ge 6 ]; then shift 6; else set --; fi; EXTRA=($PRE_ARGS "$@")
BAG=${BAG:-/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202/1/raw_1202_2012}
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
CFG=$(ros2 pkg prefix fast_lio)/share/fast_lio/config/mid360.yaml
if pgrep -x fastlio_mapping >/dev/null; then echo "fastlio_mapping が既に動いています"; exit 1; fi
mkdir -p $OUT; cd $OUT
# ros2 run を使うと終了時に本体が残るので実行ファイルを直接起動する
$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping --ros-args --params-file $CFG -p use_sim_time:=true \
  -p pcd_save.pcd_save_en:=false -p "mapping.init_pos:=$POS" -p "mapping.init_rpy_deg:=$RPY" \
  -p mapping.init_rotate_gravity:=$RG "${EXTRA[@]}" > $NAME.fastlio.log 2>&1 &
FL=$!
python3 $HERE/recorder.py $OUT/$NAME --ros-args -p use_sim_time:=true > $NAME.rec.log 2>&1 &
RC=$!
sleep 4
ros2 bag play $BAG --clock --rate $RATE --topics /livox/lidar /livox/imu > $NAME.bag.log 2>&1
sleep 5
kill -INT $RC; wait $RC
kill -INT $FL; sleep 3; kill -9 $FL 2>/dev/null; wait $FL 2>/dev/null
cp $HERE/../../Log/mat_pre.txt $OUT/${NAME}_mat_pre.txt 2>/dev/null
grep -E "initial state|gravity check|\[stats\]" $NAME.fastlio.log; tail -1 $NAME.rec.log
