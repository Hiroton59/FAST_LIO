"""段階 4：外乱を入れた走行の /localization/odom を，外乱なしの走行と同じ stamp で比べる．
使い方: python3 recovery_check.py 外乱なし_rec4.npz 外乱あり_rec4.npz
出力：外乱の時刻，status の遷移，リセットを送った時刻，誤差の推移，0.1 m・2° 以内に戻って以降ずっと保った時刻
"""
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

B = 1796210110.73
a, b = np.load(sys.argv[1]), np.load(sys.argv[2])
la, lb = a['loc'], b['loc']
ia = {round(t, 3): i for i, t in enumerate(la[:, 0])}
rows = []
for j, t in enumerate(lb[:, 0]):
    i = ia.get(round(t, 3))
    if i is None:
        continue
    dp = np.linalg.norm(la[i, 1:3] - lb[j, 1:3])
    dr = np.degrees((R.from_quat(la[i, 4:8]) * R.from_quat(lb[j, 4:8]).inv()).magnitude())
    rows.append([t - B, dp, dr, np.linalg.norm(lb[j, 8:11])])
e = np.array(rows)
inj = float(b['injected'][0]) - B if b['injected'][0] > 0 else None
st = b['status']
print(f'比べた stamp {len(e)} 個．外乱 {inj:.2f} s' if inj else f'比べた stamp {len(e)} 個．外乱なし')
prev = None
for t, s in st:
    if s != prev:
        print(f'  status {["OK","DEGRADED","LOST"][int(s)] if s >= 0 else "WAITING"} at {t - B:.2f} s'
              + (f'（外乱から {t - B - inj:+.2f} s）' if inj and t - B > inj else ''))
        prev = s
tf = b['tf']
if len(tf) > 1:
    g = np.diff(tf[:, 0]); k = np.where(g > 0.3)[0]
    for kk in k:
        t_deg = next((t - B for t, s in st if s >= 1 and t - B > (inj or 0) - 0.01), None)
        print(f'  TF map→body の途切れ {g[kk]:.3f} s：最後 {tf[kk, 0] - B:.3f} s，再開 {tf[kk + 1, 0] - B:.3f} s'
              + (f'（外乱から {tf[kk, 0] - B - inj:+.3f} s，最初の DEGRADED/LOST から {tf[kk, 0] - B - t_deg:+.3f} s）' if inj and t_deg else ''))
ip = b['initial_pose']
for r in ip:
    print(f'  /fast_lio/initial_pose at {r[0] - B:.2f} s ({r[1]:.3f}, {r[2]:.3f})')
if inj is None:
    print(f'誤差 最大 {e[:, 1].max():.4f} m / {e[:, 2].max():.3f} deg')
    sys.exit(0)
pre = e[e[:, 0] < inj]
print(f'外乱の前：最大 {pre[:, 1].max():.4f} m / {pre[:, 2].max():.3f} deg')
post = e[e[:, 0] >= inj]
bad = (post[:, 1] > 0.1) | (post[:, 2] > 2.0)
if bad.any():
    k = np.where(bad)[0][-1]
    if k + 1 < len(post):
        print(f'0.1 m・2° 以内に戻り，以降ずっと保った時刻 {post[k + 1, 0]:.2f} s（外乱から {post[k + 1, 0] - inj:.2f} s）')
    else:
        print('終わりまで 0.1 m・2° 以内に戻らなかった')
for t0 in np.arange(np.floor(inj), post[-1, 0], 1.0):
    w = post[(post[:, 0] >= t0) & (post[:, 0] < t0 + 1)]
    if len(w):
        print(f'  {t0:5.1f}〜 s：位置 最大 {w[:, 1].max():.3f} m，回転 最大 {w[:, 2].max():.2f} deg，|v| 最大 {w[:, 3].max():.2f} m/s')
k = post[:, 0] >= post[-1, 0] - 10
print(f'最後の 10 s：位置 最大 {post[k, 1].max():.4f} m，回転 最大 {post[k, 2].max():.3f} deg')
