#!/bin/bash
# 自己位置推定の 1 走行：raw_bag_test.launch.py（FAST-LIO＋guidedog_localization）で bag 2 を bag 1 の地図にかける．
# 使い方: run_loc.sh 出力dir 名前 rate init_x init_y init_yaw
#   改修前の FAST-LIO で走らせるときは PRE_WS=改修前のワークスペース を付ける（その install/setup.bash を重ねて読む）．
#   MAP=地図の PCD（既定は bag 1 の map.pcd），FLCFG=FAST-LIO の設定 yaml（既定はインストール先の mid360.yaml），
#   LOCCFG=自己位置推定の params.yaml（既定はインストール先）で差し替えられる．
# 起動前に前回のノードが残っていないかを確かめる．終了後に残ったノードは PID で止める．
HERE=$(cd $(dirname $0); pwd)
OUT=$1; NAME=$2; RATE=$3
B=${BAGDIR:-/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202}
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
[ -n "$PRE_WS" ] && source $PRE_WS/install/setup.bash
echo "fast_lio from: $(ros2 pkg prefix fast_lio)"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78} ROS_LOCALHOST_ONLY=1
if pgrep -x fastlio_mapping >/dev/null || pgrep -x localization_no >/dev/null; then echo "前回のノードが残っています"; exit 1; fi
mkdir -p $OUT; cd $OUT
python3 $HERE/loc_recorder.py $OUT/$NAME.json --ros-args -p use_sim_time:=true > $NAME.rec.log 2>&1 &
RC=$!
# & で起動した ros2 launch は SIGINT を無視するので，止めるときは SIGTERM を送る
MAP=${MAP:-$B/1/map.pcd}
FLCFG=${FLCFG:-$(ros2 pkg prefix fast_lio)/share/fast_lio/config/mid360.yaml}
LOCCFG=${LOCCFG:-$(ros2 pkg prefix guidedog_localization)/share/guidedog_localization/config/params.yaml}
echo "map: $MAP  fast_lio config: $FLCFG  params: $LOCCFG"
ros2 launch guidedog_localization raw_bag_test.launch.py bag:=$B/2/raw_1202_2015 map_path:=$MAP fast_lio_config:=$FLCFG params_file:=$LOCCFG \
  rviz:=false use_initial_pose_param:=true init_x:=$4 init_y:=$5 init_yaw:=$6 rate:=$RATE > $NAME.log 2>&1 &
LP=$!
# bag 49.4 s ÷ rate ＋ 起動待ち 3 s ＋ 余裕 8 s
sleep $(python3 -c "print(49.4/$RATE+11)")
kill -TERM $LP; wait $LP
kill -INT $RC; wait $RC
sleep 2
# 残ったノードは名前（プロセス名は 15 文字で切れる）で探して止める．pgrep -f はこのシェル自身にも当たるので使わない
for p in $(pgrep -x fastlio_mapping) $(pgrep -x localization_no) $(pgrep -x static_transfor); do
  kill -9 $p 2>/dev/null; echo "killed leftover $p"; done
for p in $(pgrep -x ros2); do grep -q "bag.play" /proc/$p/cmdline 2>/dev/null && kill -9 $p && echo "killed leftover $p"; done
tail -1 $NAME.rec.log
grep -E "初期位置合わせ(成功|失敗)|mount check|imu queue depth" $NAME.log | sed 's/.*\]: //'
echo "LOST: $(grep -c 見失 $NAME.log)"
