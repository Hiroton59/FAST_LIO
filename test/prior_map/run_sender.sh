#!/bin/bash
# FAST-LIO 単体（init_pose/run_one.sh）＋ pose_sender.py で，WAITING_POSE から bag の時刻で delay 秒後に初期位置を送る．
# 使い方: run_sender.sh 出力dir 名前 delay "[x,y,z,roll,pitch,yaw_deg]" [FAST-LIO の追加の -p 引数...]
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose
OUT=$1; NAME=$2; DELAY=$3; POSE=$4; shift 4
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77} ROS_LOCALHOST_ONLY=1
mkdir -p $OUT
python3 $HERE/pose_sender.py --ros-args -p use_sim_time:=true -p delay:=$DELAY -p "pose:=$POSE" > $OUT/$NAME.sender.log 2>&1 &
PS=$!
sleep 1
$IP/run_one.sh $OUT $NAME "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0 "$@"
kill -INT $PS; wait $PS 2>/dev/null
grep -E "WAITING_POSE at|sent at" $OUT/$NAME.sender.log | sed 's/.*\]: //'
