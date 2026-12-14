#!/bin/bash
# 統合型の 1 走行：raw_bag_fastlio_prior_map.launch.py（FAST-LIO＋guidedog_localization の fastlio_prior_map）で
# bag 2 を事前地図にかける．/Odometry を init_pose/recorder.py で 名前_odom.csv に，
# /Odometry の twist・共分散，/localization/odom，/fast_lio/health を rec3.py で 名前_rec3.npz に記録する．
# 使い方: run_fl_launch.sh 出力dir 名前 init_x init_y init_yaw [launch の追加の引数...]
# 起動前に前回のノードが残っていないかを確かめる．終了後に残ったノードは PID で止める．
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose
OUT=$1; NAME=$2; X=$3; Y=$4; YAW=$5; shift 5
B=${BAGDIR:-/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202}
MAP=${MAP:-$B/1/map_clean.pcd}
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-79} ROS_LOCALHOST_ONLY=1
if pgrep -x fastlio_mapping >/dev/null || pgrep -x localization_no >/dev/null; then echo "前回のノードが残っています"; exit 1; fi
mkdir -p $OUT; cd $OUT
python3 $IP/recorder.py $OUT/$NAME --ros-args -p use_sim_time:=true > $NAME.rec.log 2>&1 &
RC=$!
python3 $HERE/rec3.py $OUT/${NAME}_rec3.npz --ros-args -p use_sim_time:=true > $NAME.rec3.log 2>&1 &
R3=$!
# & で起動した ros2 launch は SIGINT を無視するので，止めるときは SIGTERM を送る
# MAP_VOXEL があれば FAST-LIO の localization.map_voxel を与える（段階 1〜5 の試験は 0.5．既定は 0）
VOX=(); [ -n "$MAP_VOXEL" ] && VOX=(map_voxel:=$MAP_VOXEL)
ros2 launch guidedog_localization raw_bag_fastlio_prior_map.launch.py bag:=$B/2/raw_1202_2015 map_path:=$MAP \
  use_initial_pose_param:=true init_x:=$X init_y:=$Y init_yaw:=$YAW scan_log_path:=$OUT/${NAME}_scans.txt "${VOX[@]}" "$@" > $NAME.log 2>&1 &
LP=$!
sleep 60    # bag 49.4 s ＋ 起動待ち 3 s ＋ 余裕
kill -TERM $LP; wait $LP
kill -INT $RC; wait $RC
kill -INT $R3; wait $R3
sleep 2
for p in $(pgrep -x fastlio_mapping) $(pgrep -x localization_no); do kill -9 $p 2>/dev/null; echo "killed leftover $p"; done
for p in $(pgrep -x ros2); do grep -q "bag.play" /proc/$p/cmdline 2>/dev/null && kill -9 $p && echo "killed leftover $p"; done
cp $HERE/../../Log/mat_pre.txt $OUT/${NAME}_mat_pre.txt 2>/dev/null   # 毎スキャンの状態（bg，ba，grav など）
tail -1 $NAME.rec.log; tail -1 $NAME.rec3.log
grep -E "初期位置合わせ(成功|失敗)|roll・pitch|FAST-LIO に初期位置|initial pose applied|while waiting|reference saved|static TF|waiting for the initial pose, but" $NAME.log | sed 's/.*\]: //'
