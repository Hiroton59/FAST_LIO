"""FAST-LIO の /Odometry の csv（recorder.py の出力）どうしを比べる．
最初の csv を基準に，すべての csv に共通する時刻（全部が推定を始めた後）だけで位置の差の RMS と最大を出す．
使い方: python3 cmp_traj.py 基準.csv 比較.csv ...
"""
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

A = [np.loadtxt(f, delimiter=',') for f in sys.argv[1:]]
common = set(np.round(A[0][:, 0], 6))
for a in A[1:]:
    common &= set(np.round(a[:, 0], 6))
t = np.array(sorted(common))
print(f'共通の時刻 {len(t)} 点（{t[0] - A[0][0, 0]:.2f} s 〜 {t[-1] - A[0][0, 0]:.2f} s，基準の最初の姿勢から）')
idx = [dict((round(r[0], 6), i) for i, r in enumerate(a)) for a in A]
ref = A[0][[idx[0][x] for x in t]]
for f, a, ix in zip(sys.argv[2:], A[1:], idx[1:]):
    b = a[[ix[x] for x in t]]
    d = np.linalg.norm(b[:, 1:4] - ref[:, 1:4], axis=1)
    ang = (R.from_quat(b[:, 4:8]).inv() * R.from_quat(ref[:, 4:8])).magnitude() * 180 / np.pi
    print(f'{f}: 位置の差 RMS {np.sqrt((d ** 2).mean()) * 1000:.3f} mm，最大 {d.max() * 1000:.3f} mm；回転の差 最大 {ang.max():.4f} deg；'
          f'開始 {a[0, 0] - A[0][0, 0]:+.2f} s，{len(a)} 姿勢')
