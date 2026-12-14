"""項目 3・4 の解析．使い方: python3 item34_analyze.py 出力dir

項目 3：座標系を回したときの軌跡の差（extrinsic_est_en: true／false）
  比べる前に座標系をそろえる：
    回転なし（従来方式）は静的 TF map→camera_init（(0.2992,0.0233,0.0545)，pitch 0.2618 rad）を掛けて map 座標系へ．
    pitch 15° は init_pos/init_rpy_deg で既に map 座標系．
    z 軸まわり θ は world_θ = Rz(θ)·world_0 なので，Rz(−θ) を掛けて回転なしの座標系へ戻す．
  判定（事前に決めた値）: RMS(z 15°) / RMS(pitch 15°) が 0.5〜2 なら
    「差は重力ではなく，世界座標系の軸に沿った処理（ikd-tree，格子，立方体）から来る」という仮説を支持．
  extrinsic_est_en: true のときの外部パラメータの回転の動き（mat_pre.txt の ext_euler [deg]）．
項目 4：静止中（最初の 13 s）の roll・pitch・yaw の時系列（true と false）．
  最初の跳びと，ikd-tree を作ったスキャン（照合の最初の 1 回の 1 つ前）の時刻を並べる．
"""
import sys, re, numpy as np
from scipy.spatial.transform import Rotation as R

D = sys.argv[1].rstrip('/') + '/'
P = 0.2618; t0 = np.array([0.2992, 0.0233, 0.0545])
def H(rot, t=np.zeros(3)):
    T = np.eye(4); T[:3, :3] = rot; T[:3, 3] = t; return T
T_map_ci_old = H(R.from_euler('y', P).as_matrix(), t0)
Rz = lambda deg: H(R.from_euler('z', deg, degrees=True).as_matrix())

def load(name):
    a = np.loadtxt(D + name + '_odom.csv', delimiter=',')
    Ts = np.zeros((len(a), 4, 4)); Ts[:, 3, 3] = 1
    Ts[:, :3, :3] = R.from_quat(a[:, 4:8]).as_matrix(); Ts[:, :3, 3] = a[:, 1:4]
    return a[:, 0], Ts

def cmp(n1, c1, n2, c2):
    ta, A = load(n1); tb, B = load(n2)
    _, ia, ib = np.intersect1d(np.round(ta, 4), np.round(tb, 4), return_indices=True)
    A = np.einsum('ij,njk->nik', c1, A[ia]); B = np.einsum('ij,njk->nik', c2, B[ib])
    dp = np.linalg.norm(A[:, :3, 3] - B[:, :3, 3], axis=1)
    dr = np.degrees(np.linalg.norm(R.from_matrix(
        np.einsum('nji,njk->nik', A[:, :3, :3], B[:, :3, :3])).as_rotvec(), axis=1))
    rms = np.sqrt((dp ** 2).mean()) * 1000
    print(f'    {n1} vs {n2:10s} N={len(ia)}  RMS {rms:7.1f} mm  最大 {dp.max()*1000:7.1f} mm  回転最大 {dr.max():.2f}°')
    return rms

print('== 項目 3：方式の違いによる差')
res = {}
for e in ('t', 'f'):
    print(f'  extrinsic_est_en: {"true" if e == "t" else "false"}')
    n = f'i3_none_{e}'
    res[e, 'p15'] = cmp(n, T_map_ci_old, f'i3_p15_{e}', np.eye(4))
    res[e, 'y15'] = cmp(n, np.eye(4), f'i3_y15_{e}', Rz(-15))
    try:
        res[e, 'y45'] = cmp(n, np.eye(4), f'i3_y45_{e}', Rz(-45))
    except OSError:
        pass
    r = res[e, 'y15'] / res[e, 'p15']
    print(f'    比 RMS(z 15°)/RMS(pitch 15°) = {r:.2f} → {"仮説を支持" if 0.5 <= r <= 2 else "範囲外"}（基準 0.5〜2）')

print('== 外部パラメータの回転の動き（extrinsic_est_en: true，mat_pre.txt の ext_euler = roll, pitch, yaw [deg]（ZYX），初期値は 0）')
for n in ('i3_none_t', 'i3_p15_t', 'i3_y15_t', 'i3_y45_t'):
    m = np.loadtxt(D + n + '_mat_pre.txt')
    t, ex = m[:, 0], m[:, 7:10]
    ang = np.degrees(np.linalg.norm(R.from_euler('ZYX', np.radians(ex[:, ::-1])).as_rotvec(), axis=1))
    k = ang.argmax()
    st = t < 13.0
    print(f'  {n:10s} 最大 {ang.max():.3f}°（{t[k]:.1f} s）最後 {ang[-1]:.3f}°  静止中の最大 {ang[st].max():.3f}°'
          f'  最後の roll/pitch/yaw {np.round(ex[-1], 3)}°')
    m2 = np.loadtxt(D + n.replace('_t', '_f') + '_mat_pre.txt') if n != 'i3_y45_t' else None
    if m2 is not None:
        print(f'  {n.replace("_t", "_f"):10s} 最大 {np.abs(m2[:, 7:10]).max():.3f}°（false なので 0 のはず）')

print('== 項目 4：静止中の姿勢の時系列（初期姿勢からの変化を世界座標系で [deg]，ZYX の yaw/pitch/roll）')
INIT = {'i3_none': H(np.eye(3)), 'i3_p15': T_map_ci_old}   # 与えた初期姿勢
for n in ('i3_none_t', 'i3_none_f', 'i3_p15_t', 'i3_p15_f'):
    ts, Ts = load(n)
    Ti = np.linalg.inv(INIT[n[:-2]]); Ts = np.einsum('nij,jk->nik', Ts, Ti)   # T·T0⁻¹：世界座標系での変化
    m = np.loadtxt(D + n + '_mat_pre.txt')
    tl = m[:, 0]   # 最初の LiDAR フレームからの秒（照合したスキャンの開始時刻）
    log = open(D + n + '.fastlio.log', errors='replace').read()
    nk = log.count('Initialize the map kdtree')
    eul = np.degrees(R.from_matrix(Ts[:, :3, :3]).as_euler('ZYX'))   # yaw, pitch, roll（初期値は 0）
    print(f'  {n}: ikd-tree を作ったログ {nk} 回．照合した最初のスキャンの開始 {tl[0]:.3f} s（その 1 つ前のスキャンで ikd-tree を作った）')
    for i in range(8):
        print(f'    {tl[i]:6.3f} s  yaw {eul[i,0]:+.3f}  pitch {eul[i,1]:+.3f}  roll {eul[i,2]:+.3f}  '
              f'pos {np.round(Ts[i,:3,3]*1000,1)} mm')
    st = tl < 13.0
    for j, lab in enumerate(('yaw', 'pitch', 'roll')):
        k = np.abs(eul[st, j]).argmax()
        print(f'    静止中 {lab:5s}: 最大 |{eul[st, j][k]:+.3f}|°（{tl[st][k]:.1f} s），1〜13 s の範囲 {eul[st & (tl > 1), j].min():+.3f}〜{eul[st & (tl > 1), j].max():+.3f}°')
    dp = np.linalg.norm(Ts[st, :3, 3], axis=1) * 1000
    print(f'    静止中の位置の動き 最大 {dp.max():.1f} mm')
