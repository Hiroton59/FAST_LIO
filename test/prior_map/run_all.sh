#!/bin/bash
# 統合型の試験をすべてやり直す．使い方: run_all.sh 出力dir
# 段階ごとに足していく．
HERE=$(cd $(dirname $0); pwd); OUT=${1:?出力dir}
$HERE/run_stage1.sh $OUT/stage1
$HERE/run_stage2.sh $OUT/stage2
$HERE/run_stage3.sh $OUT/stage3
$HERE/run_stage3b.sh $OUT/stage3b
$HERE/run_stage4.sh $OUT/stage4
$HERE/run_stage5.sh $OUT/stage5
$HERE/run_stage5b.sh $OUT/stage5b
$HERE/run_slam_check.sh $OUT/slam $OUT/stage5b/n1_rec4.npz
$HERE/run_relocate_check.sh $OUT/relocate $OUT/stage5b
