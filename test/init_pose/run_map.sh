#!/bin/bash
# bag 1 で地図を作る：FAST-LIO（1 倍速）の終わりに map_save サービスで地図（pcl_wait_pub）を保存し，
# prepare_map で自己位置推定用の地図にする（0.2 m に間引き，静的 TF map→camera_init を掛ける）．
# map_save サービスは pcd_save.pcd_save_en: true のときだけ保存する（false だと "Map save disabled."）．
# true だと終了時に FAST_LIO/PCD/scans.pcd も書く（config/mid360.yaml の既定と同じ動き）．
# 使い方: run_map.sh 出力dir 名前 [追加の -p 引数...]   出力: 名前_test.pcd，名前_map.pcd，名前_odom.csv
HERE=$(cd $(dirname $0); pwd); OUT=$1; NAME=$2; shift 2; EXTRA=("$@")
BAG=${BAG:-/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202/1/raw_1202_2012}
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
CFG=$(ros2 pkg prefix fast_lio)/share/fast_lio/config/mid360.yaml
if pgrep -x fastlio_mapping >/dev/null; then echo "fastlio_mapping が既に動いています"; exit 1; fi
mkdir -p $OUT; cd $OUT
$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping --ros-args --params-file $CFG -p use_sim_time:=true \
  -p pcd_save.pcd_save_en:=true -p map_file_path:=$OUT/${NAME}_test.pcd "${EXTRA[@]}" > $NAME.fastlio.log 2>&1 &
FL=$!
python3 $HERE/recorder.py $OUT/$NAME --ros-args -p use_sim_time:=true > $NAME.rec.log 2>&1 &
RC=$!
sleep 4
ros2 bag play $BAG --clock --rate 1.0 --topics /livox/lidar /livox/imu > $NAME.bag.log 2>&1
sleep 3
timeout 30 ros2 service call /map_save std_srvs/srv/Trigger > $NAME.save.log 2>&1
kill -INT $RC; wait $RC
kill -INT $FL; sleep 3; kill -9 $FL 2>/dev/null; wait $FL 2>/dev/null
# prepare_map の --tf は環境変数 PREP_TF で替えられる（extrinsic.base_to_imu.enable で地図を作ったときは "0 0 0 0 0 0"）
ros2 run guidedog_localization prepare_map $OUT/${NAME}_test.pcd $OUT/${NAME}_map.pcd --voxel 0.2 \
  --tf ${PREP_TF:-0.2992 0.0233 0.0545 0 15.00003507652495 0} | tail -1
grep -E "extrinsic|gravity check|mount check|imu queue depth|\[stats\]" $NAME.fastlio.log | sed 's/.*\]: //'
