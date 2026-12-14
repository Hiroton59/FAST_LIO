"""地図どうしを点と面の距離で比べる．地図 B の点ごとに，地図 A の近傍（半径 0.5 m 以内の最大 10 点，5 点以上）に面を当てはめ，
B の点からその面までの距離を測る．両方向の中央値を出す（0.2 m 間引きの地図では，最近傍の距離は点の間隔の分だけ大きく出る）．
使い方: python3 map_compare.py A.pcd B.pcd
"""
import sys, os, numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from clean_map import read_pcd


def p2plane(A, Bp):
    tree = cKDTree(A); d, idx = tree.query(Bp, k=10, distance_upper_bound=0.5)
    out = []
    for p, dd, ii in zip(Bp, d, idx):
        ii = ii[np.isfinite(dd)]
        if len(ii) < 5:
            continue
        q = A[ii]; c = q.mean(0); n = np.linalg.svd(q - c)[2][2]
        out.append(abs((p - c) @ n))
    return np.array(out)


a = read_pcd(sys.argv[1]).astype(float); b = read_pcd(sys.argv[2]).astype(float)
ab = p2plane(a, b); ba = p2plane(b, a)
nn = cKDTree(a).query(b)[0]
print(f'{os.path.basename(sys.argv[1])} と {os.path.basename(sys.argv[2])}：点と面の距離 中央値 {np.median(ab) * 100:.2f} / {np.median(ba) * 100:.2f} cm'
      f'（90% {np.percentile(ab, 90) * 100:.1f} / {np.percentile(ba, 90) * 100:.1f} cm，面を当てはめられた点 {len(ab)} / {len(ba)}），参考：最近傍の距離の中央値 {np.median(nn) * 100:.1f} cm')
