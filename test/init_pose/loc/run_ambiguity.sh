#!/bin/bash
# 初期化の曖昧さ：bag 2 の静止区間の 20 スキャン（odom 座標系）と T_odom_base を記録し，
# 初期位置 (−1.45, −0.05) と (0, 0) で yaw を 8 方向から始めた NDT の一致率を CSV に出す．
# 使い方: run_ambiguity.sh 出力dir
HERE=$(cd $(dirname $0); pwd); OUT=$1
B=${BAGDIR:-/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202}
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-79} ROS_LOCALHOST_ONLY=1
if pgrep -x fastlio_mapping >/dev/null; then echo "fastlio_mapping が既に動いています"; exit 1; fi
mkdir -p $OUT; cd $OUT
g++ -O2 -std=c++17 -fopenmp $HERE/init_ambiguity.cpp -o init_ambiguity \
  -I/home/hurolab/slam_ws/src/guidedog_localization/include -I/usr/include/pcl-1.12 -I/usr/include/eigen3 \
  -lpcl_common -lpcl_io -lpcl_kdtree -lpcl_search -lpcl_features -lpcl_filters -lpcl_registration || exit 1
CFG=$(ros2 pkg prefix fast_lio)/share/fast_lio/config/mid360.yaml
$(ros2 pkg prefix fast_lio)/lib/fast_lio/fastlio_mapping --ros-args --params-file $CFG -p use_sim_time:=true \
  -p pcd_save.pcd_save_en:=false > amb_fastlio.log 2>&1 &
FL=$!
python3 $HERE/dump_init_scans.py $OUT/bag2 --ros-args -p use_sim_time:=true > amb_dump.log 2>&1 &
DP=$!
sleep 4
ros2 bag play $B/2/raw_1202_2015 --clock --rate 1.0 --topics /livox/lidar /livox/imu > amb_bag.log 2>&1 &
BP=$!
wait $DP
kill -INT $BP; wait $BP 2>/dev/null
kill -INT $FL; sleep 3; kill -9 $FL 2>/dev/null; wait $FL 2>/dev/null
grep saved amb_dump.log
./init_ambiguity $B/1/map.pcd bag2_scan_odom.pcd $(cat bag2_T_odom_base.txt) -1.45 -0.05 0 0 > ambiguity.csv 2> ambiguity_rot.csv
python3 $HERE/ambiguity_summary.py ambiguity.csv
# 修正案 1 の確認：ノードの initialAlign を yaw の範囲 ±30° と全周（π）で (0,0,0) と正しい初期位置から
g++ -O2 -std=c++17 -fopenmp $HERE/fullyaw.cpp -o fullyaw \
  -I/home/hurolab/slam_ws/src/guidedog_localization/include -I/usr/include/pcl-1.12 -I/usr/include/eigen3 \
  -lpcl_common -lpcl_io -lpcl_kdtree -lpcl_search -lpcl_features -lpcl_filters -lpcl_registration && \
  ./fullyaw $B/1/map.pcd bag2_scan_odom.pcd $(cat bag2_T_odom_base.txt)
