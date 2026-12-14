#!/bin/bash
# 段階 5 のやり直しの 1 走行：guide_dog_robot の slam.launch.py（localization_mode:=prior_map，Livox ドライバの代わりに bag 2 を 1 倍速で再生）
# で統合型を起動し，rec4.py と tf_graph_check.py で記録する．run_fl4.sh（raw_bag_fastlio_prior_map.launch.py）と同じ記録と同じ初期位置．
# 使い方: run_slam4.sh 出力dir 名前 [slam.launch.py の追加の引数...]
#   GO2BRINGUP：guide_dog_robot/guidedog_bringup をビルドした install（既定は scratch．go2_mpc_ws の install は変えない）
#   base_odom_node は slam.launch.py が起動する（GO2ODOM の install のもの）．TRACKER_T は追従ノードだけを起動する
# 環境変数
#   INJECT_T, INJECT_DX, INJECT_DYAW  外乱（bag の開始からの秒，base_link の x 方向のずれ [m]，yaw [deg]）．INJECT_T=0 で無し
#   TRACKER_T  >0 なら base_odom_node（TF map→base_link → /odom_base）と go2_trajectory_tracker（pose_source odom，
#              /odom_base，pose_timeout 0.5 s）を起動し，bag の開始から TRACKER_T 秒で ~/start を呼ぶ．
#              追従の要求は /stage4_test/sport_request に出す（ROS_LOCALHOST_ONLY=1，ドメイン 79 なので実機には届かない）．
#              base_odom_node は ~/go2_mpc_ws/src/guide_dog_robot/guidedog_odometry を GO2ODOM（既定は scratch）に
#              ビルドしたもの（元のリポジトリは変えない）．
# 起動前に前回のノードが残っていないかを確かめる．終了後に残ったノードは PID で止める．
HERE=$(cd $(dirname $0); pwd)
OUT=$1; NAME=$2; shift 2
B=${BAGDIR:-/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202}
MAP=${MAP:-$B/1/map_level2.pcd}
GO2ODOM=${GO2ODOM:-/tmp/claude-1000/s/608590407479/scratchpad/go2odom/install}
GO2BRINGUP=${GO2BRINGUP:-/tmp/claude-1000/s/608590407479/scratchpad/go2bringup/install}
source /opt/ros/humble/setup.bash; source /home/hurolab/slam_ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-79} ROS_LOCALHOST_ONLY=1
# lo はマルチキャストできないので CycloneDDS の参加者の番号が既定の上限で足りなくなる（追従の試験はノードが多い）．試験の間だけ上限を上げる
export CYCLONEDDS_URI=${CYCLONEDDS_URI:-'<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>60</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'}
for x in fastlio_mapping localization_no base_odom_node trajectory_trac static_transfor; do
  if pgrep -x $x >/dev/null; then echo "前回のノードが残っています: $x"; exit 1; fi
done
mkdir -p $OUT; cd $OUT
python3 $HERE/rec4.py $OUT/${NAME}_rec4.npz --ros-args -p use_sim_time:=true \
  -p inject_t:=${INJECT_T:-0.0} -p inject_dx:=${INJECT_DX:-0.5} -p inject_dyaw_deg:=${INJECT_DYAW:-15.0} > $NAME.rec4.log 2>&1 &
R4=$!
EXTRA=()
if [ "${TRACKER_T:-0}" != "0" ]; then
  ( source /home/hurolab/unitree_ros2/cyclonedds_ws/install/setup.bash   # unitree_api（追従の要求の型）
    source /home/hurolab/go2_mpc_ws/install/setup.bash
    exec ros2 run go2_trajectory_tracker trajectory_tracker_node --ros-args -p use_sim_time:=true \
      -p pose_source:=odom -p odom_topic:=/odom_base -p request_topic:=/stage4_test/sport_request \
      -p safety.pose_timeout:=0.5 -p trajectory.length:=100.0 \
      -p safety.start_tolerance:=1000.0 -p safety.start_yaw_tolerance:=10.0 \
      -p safety.abort_distance:=1000.0 -p safety.pause_distance:=1000.0 -p safety.max_pause_time:=1000.0 \
      -p safety.overshoot_margin:=1000.0 -p safety.backward_margin:=1000.0 -p safety.run_time_margin:=1000.0 \
      -p safety.progress_min_expected:=1000.0 ) > $NAME.tracker.log 2>&1 &
  EXTRA+=($!)
  python3 - $TRACKER_T > $NAME.tracker_start.log 2>&1 <<'PY' &
import sys, time, rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
rclpy.init(); n = Node('tracker_starter', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
c = n.create_client(Trigger, '/go2_trajectory_tracker/start'); T = 1796210110.73 + float(sys.argv[1])
while rclpy.ok() and n.get_clock().now().nanoseconds * 1e-9 < T: rclpy.spin_once(n, timeout_sec=0.01)
c.wait_for_service(5.0); f = c.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=5.0)
r = f.result(); print(f'start at {n.get_clock().now().nanoseconds * 1e-9 - 1796210110.73:.2f} s: {r.success if r else None} {r.message if r else ""}')
PY
  EXTRA+=($!)
fi
python3 $HERE/tf_graph_check.py $OUT/${NAME}_tf.json --ros-args -p use_sim_time:=true > $NAME.tf.log 2>&1 &
TG=$!
# & で起動した ros2 launch は SIGINT を無視するので，止めるときは SIGTERM を送る
( source /home/hurolab/livox_ws/install/setup.bash; source $GO2ODOM/setup.bash; source $GO2BRINGUP/setup.bash
  exec ros2 launch guidedog_bringup slam.launch.py localization_mode:=prior_map use_livox_driver:=false use_sim_time:=true map_path:=$MAP \
  use_initial_pose_param:=true init_x:=-1.45 init_y:=-0.05 init_yaw:=-2.988 "$@" ) > $NAME.log 2>&1 &
LP=$!
sleep 3     # raw_bag_fastlio_prior_map.launch.py の bag_delay と同じ
ros2 bag play $B/2/raw_1202_2015 --clock --rate 1.0 --topics /livox/lidar /livox/imu > $NAME.bag.log 2>&1 &
BP=$!
sleep 60    # bag 49.4 s ＋ 起動待ち 3 s ＋ 余裕
kill -TERM $LP; wait $LP
kill -INT $R4; wait $R4
kill -INT $TG; wait $TG
kill -TERM $BP 2>/dev/null; wait $BP 2>/dev/null
for p in "${EXTRA[@]}"; do kill -TERM $p 2>/dev/null; wait $p 2>/dev/null; done   # & で起動したものは SIGINT を無視する
sleep 2
for x in fastlio_mapping localization_no base_odom_node trajectory_trac; do
  for p in $(pgrep -x $x); do kill -9 $p 2>/dev/null; echo "killed leftover $x $p"; done
done
for p in $(pgrep -x ros2); do grep -q "bag.play" /proc/$p/cmdline 2>/dev/null && kill -9 $p && echo "killed leftover $p"; done
cp $HERE/../../Log/mat_pre.txt $OUT/${NAME}_mat_pre.txt 2>/dev/null
tail -1 $NAME.rec4.log
