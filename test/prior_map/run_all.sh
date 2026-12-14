#!/bin/bash
# 統合型の試験をすべてやり直す．使い方: run_all.sh 出力dir
# 段階ごとに足していく．今は段階 1 だけ．
HERE=$(cd $(dirname $0); pwd); OUT=${1:?出力dir}
$HERE/run_stage1.sh $OUT/stage1
