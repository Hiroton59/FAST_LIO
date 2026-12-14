"""初期姿勢の試験の解析と判定．使い方: python3 analyze.py 出力dir

判定基準（2026/12/14 の結果を元に決めた．README.md 参照）
  A. 同じ設定の 2 回が完全に一致する（決定的に動いている前提の確認）
  B. 従来方式と新方式の map 座標系での軌跡：RMS 0.1 m 以下，床の傾きの差 0.5° 以下
     （1 mm 以内は判定できない：初期位置を 1 µm ずらすだけで 2 cm 変わるため）
  C. 誤った角度 θ：床の傾き = 新方式の床の傾き + (15° − θ) が 0.5° 以内
  D. 重力を回さない誤実装を検出できる：静止区間で姿勢が初期値から 3° 以上動く
     （正しい実装は 1.2° 以内）
"""
import sys, numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R

D = sys.argv[1].rstrip('/') + '/'
t0 = np.array([0.2992, 0.0233, 0.0545]); P = np.degrees(0.2618)
def H(rot, t):
    T = np.eye(4); T[:3, :3] = rot; T[:3, 3] = t; return T
Ry = lambda deg: R.from_euler('y', deg, degrees=True).as_matrix()
T_map_ci_old = H(Ry(P), t0)
OLD = ('c1', 'n1', 'n2')   # 従来方式（静的 TF で回す）の走行

def load(name, to_map=True):
    a = np.loadtxt(D + name + '_odom.csv', delimiter=',')
    Ts = np.array([H(R.from_quat(r[4:8]).as_matrix(), r[1:4]) for r in a])
    if to_map and name.startswith(OLD):
        Ts = np.einsum('ij,njk->nik', T_map_ci_old, Ts)
    return a[:, 0], Ts

def diff(A, B):
    dp = np.linalg.norm(A[:, :3, 3] - B[:, :3, 3], axis=1)
    dr = np.degrees(np.linalg.norm(R.from_matrix(
        np.einsum('nji,njk->nik', A[:, :3, :3], B[:, :3, :3])).as_rotvec(), axis=1))
    return dp, dr

def cmp(n1, n2, corr=np.eye(4), to_map=True, shift=None):
    ta, A = load(n1, to_map); tb, B = load(n2, to_map)
    _, ia, ib = np.intersect1d(np.round(ta, 4), np.round(tb, 4), return_indices=True)
    A = A[ia]; B = np.einsum('ij,njk->nik', corr, B[ib])
    if shift is not None: B[:, :3, 3] -= shift
    dp, dr = diff(A, B); rms = np.sqrt((dp ** 2).mean())
    print(f'  {n1:>11s} vs {n2:<12s} N={len(ia):4d}  位置 最大 {dp.max()*1000:8.3f} mm  RMS {rms*1000:8.3f} mm  回転 最大 {dr.max():.4f}°')
    return rms, dp.max()

def floor_tilt(name):
    """軌跡の下の点に床平面を当てはめ，法線の y 軸まわりの傾き [deg] を返す（正：法線が +x 側）"""
    c = np.load(D + name + '_cloud.npy').astype(np.float64)
    if name.startswith(OLD):
        c = c @ T_map_ci_old[:3, :3].T + T_map_ci_old[:3, 3]
    _, Ts = load(name); tr = Ts[:, :3, 3]
    d, i = cKDTree(tr[:, :2]).query(c[:, :2])
    sel = c[(d < 4.0) & (c[:, 2] < tr[i, 2] - 0.15)]
    rng = np.random.default_rng(0); best = (0, None)
    for _ in range(3000):
        p = sel[rng.choice(len(sel), 3, replace=False)]
        n = np.cross(p[1] - p[0], p[2] - p[0]); nn = np.linalg.norm(n)
        if nn < 1e-6: continue
        n /= nn
        if abs(n[2]) < np.cos(np.radians(45)): continue
        k = (np.abs((sel - p[0]) @ n) < 0.03).sum()
        if k > best[0]: best = (k, n, p[0])
    _, n, q0 = best
    for _ in range(3):
        Q = sel[np.abs((sel - q0) @ n) < 0.03]
        n = np.linalg.eigh(np.cov((Q - Q.mean(0)).T))[1][:, 0]; q0 = Q.mean(0)
    if n[2] < 0: n = -n
    ty = np.degrees(np.arctan2(n[0], n[2]))
    print(f'  {name:>11s} 床の法線 [{n[0]:+.4f} {n[1]:+.4f} {n[2]:+.4f}]  傾き {np.degrees(np.arccos(n[2])):5.2f}°（y 軸まわり {ty:+6.2f}°）')
    return ty

def static_attitude_change(name, deg, t_static=13.0):
    t, T = load(name); m = (t - t[0]) < t_static
    d = np.degrees(np.linalg.norm((R.from_matrix(Ry(deg)).inv() * R.from_matrix(T[m, :3, :3])).as_rotvec(), axis=1))
    print(f'  {name:>11s} 静止区間で初期姿勢からの変化 最大 {d.max():.3f}°')
    return d.max()

ok = {}
print('A. 再現性')
ok['A'] = cmp('c1_old_a', 'c1_old_b')[1] == 0 and cmp('c2_new_a', 'c2_new_b')[1] == 0
print('参考：推定に影響しないはずの摂動（camera_init 座標系で比較）')
cmp('c1_old_a', 'n1_shift1um', to_map=False, shift=np.array([1e-6, 0, 0]))
cmp('c1_old_a', 'n2_shift25cm', to_map=False, shift=np.array([0.25, 0, 0]))
cmp('c2_new_a', 'n3_pitch1e4')
print('B. 従来方式と新方式（map 座標系）')
rms, _ = cmp('c1_old_a', 'c2_new_a')
f1, f2 = floor_tilt('c1_old_a'), floor_tilt('c2_new_a')
ok['B'] = rms <= 0.1 and abs(f1 - f2) <= 0.5
print('C. 誤った角度')
okc = True
for name, th in [('c3_p00', 0.0), ('c3_p30', 30.0)]:
    cmp('c2_new_a', name, H(Ry(P), t0) @ np.linalg.inv(H(Ry(th), t0)))   # 角度の差を戻して比較
    f = floor_tilt(name); exp = f2 - (P - th)
    print(f'      期待 {exp:+.2f}°，差 {f - exp:+.2f}°')
    okc &= abs(f - exp) <= 0.5
ok['C'] = okc
print('D. 重力を回さない誤実装の検出')
good = static_attitude_change('c2_new_a', P); bad = static_attitude_change('c4_nograv', P)
cmp('c2_new_a', 'c4_nograv')
ok['D'] = good < 3.0 and bad >= 3.0
print('判定:', '  '.join(f'{k}:{"合格" if v else "不合格"}' for k, v in ok.items()))
sys.exit(0 if all(ok.values()) else 1)
