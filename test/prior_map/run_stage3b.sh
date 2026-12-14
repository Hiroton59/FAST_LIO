#!/bin/bash
# 段階 3 の後の確認（すべて 1 倍速）．使い方: run_stage3b.sh 出力dir
#  1. bag 1 を地図作成モード（既定）で走らせ，走行の終わりの grav と ba を記録（mat_pre）．grav の収束を見る
#  2. その grav で map_clean を水平にした map_level2 を作る（ba もメタデータに書く）．床と天井の法線（判定：0.3° 以内）
#  3. map_level2 で統合型（NDT の roll・pitch）と tilt_from_imu（(x, y, yaw) だけ）．
#     判定（事前に決めた基準）：自己位置推定の走行の終わりの ba と地図作成の終わりの ba の差が各軸 0.03 m/s² 以内，
#     50 スキャン後の重力と地図の重力の差 1° 未満
#  4. 地図どうしの点と面の距離
# 2 の --gravity と --ba の数値は，1 を 2026/12/14 に走らせた結果（下の analyze の出力と同じになるはず．決定的なので）．
set -e
HERE=$(cd $(dirname $0); pwd); IP=$HERE/../init_pose; OUT=$1; mkdir -p $OUT
# 段階 5 のやり直しで localization.map_voxel の既定を 0 にした．この段階の結果（README）は旧既定 0.5 で得たので，0.5 に固定して走らせる
export MAP_VOXEL=0.5 PRE_ARGS="-p localization.map_voxel:=0.5"
B=/home/hurolab/slam_ws/src/guidedog_localization/bag/20261202
$IP/run_one.sh $OUT map1 "[0.0,0.0,0.0]" "[0.0,0.0,0.0]" true 1.0
python3 - $OUT/map1_mat_pre.txt <<'PY'
import sys, numpy as np
from scipy.spatial.transform import Rotation as R
d = np.loadtxt(sys.argv[1]); t = d[:, 0]; g = d[:, 22:25]; gn = g / np.linalg.norm(g, axis=1)[:, None]
ang = np.degrees(np.arccos(np.clip(gn @ gn[-1], -1, 1))); h = t >= t[-1] / 2
gm = R.from_euler('y', 15.00003507652495, degrees=True).as_matrix() @ gn[-1]
print(f'後半の grav の変化：終わりからの角度 最大 {ang[h].max():.3f} deg，最後の 10 s {ang[t >= t[-1] - 10].max():.3f} deg')
print(f'終わりの grav（map）{gm.round(9).tolist()}，ba {d[-1, 19:22].tolist()}')
PY
python3 $HERE/level_map.py $B/1/map_clean.pcd $B/1/map_level2.pcd --gravity 0.031476902 0.002831481 -0.999500469 \
  --ba -0.0820225 0.0146938 -0.128643 \
  --source "bag 1 を地図作成モード（mid360.yaml の既定，1 倍速）で走らせた終わり（t=62.0 s）の grav を camera_init から map に直した（Ry(15.00003507652495°)）"
python3 $HERE/plane_normals.py $B/1/map_level.pcd $B/1/map_level2.pcd
MAP=$B/1/map_level2.pcd $HERE/run_fl_launch.sh $OUT L_level2 -1.45 -0.05 -2.988
python3 $HERE/bias_check.py $B/1/map_level2.yaml $OUT/L_level2_mat_pre.txt $OUT/L_level2.log
export BAG=$B/2/raw_1202_2015
$HERE/run_sender.sh $OUT TI_level2 0.0 "[-1.4396,-0.0406,0.0465,0.0,0.0,-171.357]" -p localization.enable:=true \
  -p extrinsic.base_to_imu.enable:=true -p extrinsic.publish_static_tf:=true \
  -p localization.prior_map_path:=$B/1/map_level2.pcd -p localization.tilt_from_imu:=true
grep -E "tilt_from_imu:|reference saved" $OUT/TI_level2.fastlio.log | sed 's/.*\]: //'
python3 $HERE/bias_check.py $B/1/map_level2.yaml $OUT/TI_level2_mat_pre.txt $OUT/TI_level2.fastlio.log || true
python3 $HERE/map_compare.py $B/1/map_level.pcd $B/1/map_level2.pcd
python3 $HERE/map_compare.py $B/1/map_clean.pcd $B/1/map_clean.pcd
