"""段階 3 の twist と共分散の確認．rec3.py の npz を読む．
twist：/localization/odom の姿勢（map→base_link）の中心差分から base_link の軸での速度を求め，
  (a) FAST-LIO の twist（レバーアームの補正あり．/localization/odom の twist）
  (b) 補正なし（/Odometry の linear から ω×r を引き，base_link の軸に回したもの）
と比べる．判定（事前に決めた基準）：yaw の角速度（姿勢の差分）が 0.3 rad/s 以上の区間で，(a) の RMS < (b) の RMS．
共分散：/Odometry の位置（m²）と回転（rad²）の分散の対角を，最初・途中・最後で表示する．
使い方: python3 twist_check.py 記録.npz
"""
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

d = np.load(sys.argv[1])
loc, fl = d['loc'], d['fl']
R_bi = R.from_euler('y', 15.00003507652495, degrees=True).as_matrix()   # base_link→IMU の回転
r_ib = -R_bi.T @ np.array([0.2992, 0.0233, 0.0545])                     # base_link の原点（IMU 座標系）

# 同じ時刻の /Odometry と /localization/odom
fi = {round(r[0], 6): r for r in fl}
loc = np.array([r for r in loc if round(r[0], 6) in fi])
t = loc[:, 0]; p = loc[:, 1:4]; Rm = R.from_quat(loc[:, 4:8])
k = np.arange(1, len(t) - 1)
dt = t[k + 1] - t[k - 1]
v_w = (p[k + 1] - p[k - 1]) / dt[:, None]
v_diff = Rm[k].inv().apply(v_w)
yaw = np.unwrap(Rm.as_euler('ZYX')[:, 0])
yaw_rate = (yaw[k + 1] - yaw[k - 1]) / dt
v_lever = loc[k, 8:11]
flk = np.array([fi[round(x, 6)] for x in t[k]])
v_nolever = (R_bi @ (flk[:, 8:11] - np.cross(flk[:, 11:14], r_ib)).T).T

sel = np.abs(yaw_rate) >= 0.3
def rms(a, m):
    return np.sqrt((np.linalg.norm(a[m], axis=1) ** 2).mean())
print(f'標本 {len(k)}（中心差分，時間間隔の中央値 {np.median(dt):.3f} s），|yaw の角速度| ≥ 0.3 rad/s：{sel.sum()} 標本（最大 {np.abs(yaw_rate).max():.2f} rad/s）')
print(f'r（base_link の原点，IMU 座標系）= {np.round(r_ib, 4)}，|ω×r| の最大（選んだ区間）{np.linalg.norm(np.cross(flk[sel, 11:14], r_ib), axis=1).max():.3f} m/s')
for name, m in (('|yaw の角速度| ≥ 0.3', sel), ('全区間', np.ones_like(sel))):
    a, b = rms(v_lever - v_diff, m), rms(v_nolever - v_diff, m)
    print(f'{name}：姿勢の差分との差 RMS  補正あり {a:.4f} m/s，補正なし {b:.4f} m/s')
a, b = rms(v_lever - v_diff, sel), rms(v_nolever - v_diff, sel)
print('判定：' + ('合格（補正ありのほうが小さい）' if a < b else '不合格（補正ありのほうが小さくない）'))

c = d['fl_cov']; tc = d['fl_twist_cov']
print('共分散（/Odometry）：位置の分散 [m²] と回転の分散 [rad²]（対角），速度の分散 [m²/s²]')
for i in (0, 1, len(c) // 2, len(c) - 1):
    C = c[i].reshape(6, 6); T = tc[i].reshape(6, 6)
    print(f'  {fl[i, 0] - fl[0, 0]:6.2f} s：位置 {np.diag(C)[:3]}，回転 {np.diag(C)[3:]}，'
          f'σ 位置 {np.sqrt(np.diag(C)[:3]).max() * 100:.2f} cm・回転 {np.degrees(np.sqrt(np.diag(C)[3:])).max():.3f} deg，速度 {np.diag(T)[:3]}')
h = d['health']
print(f'health {len(h)} 件：effct_feat_num 中央値 {np.median(h[:, 1]):.0f}（最小 {h[:, 1].min():.0f}），res_mean_last 中央値 {np.median(h[:, 2]):.4f} m，'
      f'points_down 中央値 {np.median(h[:, 3]):.0f}，speed 最大 {h[:, 4].max():.2f} m/s，proc_ms 平均 {h[:, 5].mean():.2f} 最大 {h[:, 5].max():.2f}')
