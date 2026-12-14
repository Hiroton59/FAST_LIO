#!/bin/bash
# 5b-3：guide_dog_robot の slam.launch.py の確認．判定基準は README の 5b-3（走らせる前に決めたもの）．
# 使い方: run_slam_check.sh 出力dir 基準の走行_rec4.npz（run_stage5b.sh の n1：raw_bag_fastlio_prior_map.launch.py，同じ設定）
HERE=$(cd $(dirname $0); pwd); OUT=${1:?出力dir}; REF=${2:?n1_rec4.npz}; mkdir -p $OUT
E="python3 $HERE/stage5_eval.py"
echo "== mapping（既定）が変更前と同じか"
$HERE/check_slam_mapping.sh $OUT/mapping
echo "== prior_map（bag 2，Livox ドライバの代わりに再生．既定 stop_tf_on degraded，静止を待つ，map_level2）×3，追従を 14 s に開始"
for i in 1 2 3; do
  TRACKER_T=14.0 $HERE/run_slam4.sh $OUT s$i > /dev/null 2>&1
  echo "-- s$i"
  grep -E "TF の二重" $OUT/s$i.tf.log; python3 -c "import json; d = json.load(open('$OUT/s${i}_tf.json')); print('  /tf', d['tf'], '/tf_static', list(d['tf_static']), '出しているノード', d['publishers'])"
  $E init $OUT/s$i.log; $E status $OUT/s${i}_rec4.npz 2>/dev/null | tr '\n' ' '; echo
  $E odombase $OUT/s${i}_rec4.npz 2>/dev/null
  cat $OUT/s$i.tracker_start.log | grep "start at"
  echo "  追従：started $(grep -c 'trajectory tracking started' $OUT/s$i.tracker.log) 回，pose lost $(grep -c 'pose lost' $OUT/s$i.tracker.log) 回，「]: stop:」 $(grep -c ']: stop:' $OUT/s$i.tracker.log) 回，最後の t= 行：$(grep -o 't=[0-9.]* pose=([^)]*)' $OUT/s$i.tracker.log | tail -1)"
  grep -E "static TF|prior map" $OUT/s$i.log | sed 's/.*\]: //' | head -4
done
echo "-- raw_bag_fastlio_prior_map.launch.py（$REF）との差"
$E runs $REF $OUT/s1_rec4.npz $OUT/s2_rec4.npz $OUT/s3_rec4.npz 2>/dev/null
