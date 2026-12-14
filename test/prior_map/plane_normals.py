"""地図の床と天井の法線が z 軸から何度傾いているかを調べる．
z の分布の下側と上側の山（床と天井）の付近の点に平面を当てはめる（外れた点を除きながら 3 回）．
地図が傾いていると z の帯では床の一部しか入らないので，当てはめた平面から 0.15 m 以内の点を全体から選び直して 5 回くり返す．
使い方: python3 plane_normals.py 地図.pcd ...
"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from clean_map import read_pcd


def fit(p):
    for _ in range(3):
        c = p.mean(0); u, s, vt = np.linalg.svd(p - c, full_matrices=False); n = vt[2]
        d = np.abs((p - c) @ n); p = p[d < max(0.03, 2.5 * np.median(d))]
    n = n if n[2] > 0 else -n
    return n, len(p), np.degrees(np.arccos(abs(n[2]))), np.degrees(np.arctan2(-n[0], n[2])), np.degrees(np.arctan2(n[1], n[2]))


for f in sys.argv[1:]:
    x = read_pcd(f)
    h, e = np.histogram(x[:, 2], bins=np.arange(x[:, 2].min(), x[:, 2].max() + 0.05, 0.05))
    mid = len(h) // 2
    zf = e[np.argmax(h[:mid])] + 0.025; zc = e[mid + np.argmax(h[mid:])] + 0.025
    for name, z in (('床', zf), ('天井', zc)):
        sel = np.abs(x[:, 2] - z) < 0.15
        for _ in range(5):
            n, k, tilt, pitch, roll = fit(x[sel])
            c = x[sel].mean(0)
            sel = np.abs((x - c) @ n) < 0.15
        print(f'{os.path.basename(f)} {name}（z≈{z:.2f} m，{k} 点）：法線と z 軸の角度 {tilt:.3f} deg（x 方向 {pitch:+.3f}，y 方向 {roll:+.3f}）')
