"""項目 1：1 倍速での非決定性の原因の切り分け．使い方: python3 item1_analyze.py 出力dir

条件（各 3 回）: d_default（map_en: true，IMU キュー 10）／d_nomap（map_en: false）
                 ／d_q200（キュー 200）／d_nomapq200（両方）
判定（事前に決めた値）: 3 回の軌跡の差が，どの 2 回の組でも RMS 1 mm 以下なら「決定的」．
受信数は bag の中の数（bag 1: IMU 12406，lidar 621）との差を出す．
"""
import sys, re, itertools, numpy as np
from scipy.spatial.transform import Rotation as R

D = sys.argv[1].rstrip('/') + '/'
CONDS = ['d_default', 'd_nomap', 'd_q200', 'd_nomapq200']
BAG_IMU, BAG_LIDAR = 12406, 621
THRESH_MM = 1.0

def load(name):
    a = np.loadtxt(D + name + '_odom.csv', delimiter=',')
    Ts = np.zeros((len(a), 4, 4)); Ts[:, 3, 3] = 1
    Ts[:, :3, :3] = R.from_quat(a[:, 4:8]).as_matrix(); Ts[:, :3, 3] = a[:, 1:4]
    return a[:, 0], Ts

def cmp(n1, n2):
    ta, A = load(n1); tb, B = load(n2)
    _, ia, ib = np.intersect1d(np.round(ta, 4), np.round(tb, 4), return_indices=True)
    A, B = A[ia], B[ib]
    dp = np.linalg.norm(A[:, :3, 3] - B[:, :3, 3], axis=1)
    dr = np.degrees(np.linalg.norm(R.from_matrix(
        np.einsum('nji,njk->nik', A[:, :3, :3], B[:, :3, :3])).as_rotvec(), axis=1))
    return len(ia), len(ta), len(tb), np.sqrt((dp ** 2).mean()) * 1000, dp.max() * 1000, dr.max()

def stats(name):
    s = open(D + name + '.fastlio.log', errors='replace').read()
    m = re.search(r'imu received (\d+), lidar received (\d+), scans processed (\d+), '
                  r'process time mean ([\d.]+) ms max ([\d.]+) ms', s)
    h = re.search(r'first half mean ([\d.]+) ms, second half mean ([\d.]+) ms', s)
    p = re.search(r'map publish calls (\d+), ms: ([\d. ]+)', s)
    return m.groups() if m else None, h.groups() if h else None, p.groups() if p else None

verdict = {}
for c in CONDS:
    runs = [f'{c}_{i}' for i in (1, 2, 3)]
    print(f'== {c}')
    for r in runs:
        m, h, p = stats(r)
        if m:
            print(f'  {r:15s} IMU {m[0]}（bag との差 {int(m[0]) - BAG_IMU:+d}） lidar {m[1]}（{int(m[1]) - BAG_LIDAR:+d}）'
                  f' 処理 {m[2]} スキャン，平均 {m[3]} ms 最大 {m[4]} ms，前半 {h[0]} / 後半 {h[1]} ms'
                  + (f'，地図送出 {p[0]} 回 {p[1].strip()}' if p else '，地図送出なし'))
        else:
            print(f'  {r:15s} [stats] 行なし')
    worst = 0
    for a, b in itertools.combinations(runs, 2):
        n, na, nb, rms, mx, rot = cmp(a, b)
        worst = max(worst, rms)
        print(f'  {a} vs {b}: 共通 {n}（{na}/{nb}）  RMS {rms:8.3f} mm  最大 {mx:8.3f} mm  回転最大 {rot:.4f}°')
    verdict[c] = worst <= THRESH_MM
    print(f'  判定: {"決定的" if verdict[c] else "決定的でない"}（最大の RMS {worst:.3f} mm，基準 {THRESH_MM} mm 以下）')
print('決定的になった条件:', [c for c in CONDS if verdict[c]] or 'なし')
