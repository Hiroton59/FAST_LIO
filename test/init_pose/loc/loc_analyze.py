"""raw_bag_test の記録から LOST の回数・時刻，前後の一致率と補正量，棄却の理由を表にする．
時刻は bag の最初のスキャン（/Odometry の最初の時刻）からの秒．"""
import json, re, sys, numpy as np
from scipy.spatial.transform import Rotation as R
D = sys.argv[1].rstrip('/') + '/'
BAG_END = 49.4
def H(p): T = np.eye(4); T[:3, :3] = R.from_quat(p[3:7]).as_matrix(); T[:3, 3] = p[0:3]; return T
T_odom_ci = np.eye(4); T_odom_ci[:3, :3] = R.from_euler('y', 0.2618).as_matrix(); T_odom_ci[:3, 3] = [0.2992, 0.0233, 0.0545]
for name in sys.argv[2:]:
    d = json.load(open(D + name + '.json'))
    odom = np.array(d['odom']); t0 = odom[0, 0]
    st = [(t - t0, s) for t, s in d['status']]
    inl = np.array([(t - t0, v) for t, v in d['inlier']])
    tf = np.array(d['tf']); tf[:, 0] -= t0
    # 補正量：map→odom の 0.5 s ごとの変化を，そのときのロボット位置で評価
    ot = odom[:, 0] - t0
    def robot_odom(t):
        i = min(np.searchsorted(ot, t), len(ot) - 1); return T_odom_ci @ H(odom[i, 1:8])
    corr = []
    for k in range(len(tf)):
        j = np.searchsorted(tf[:, 0], tf[k, 0] - 0.5)
        if j >= k: continue
        A, B = H(tf[j, 1:8]), H(tf[k, 1:8]); Tob = robot_odom(tf[k, 0])
        dp = np.linalg.norm((B @ Tob)[:3, 3] - (A @ Tob)[:3, 3])
        dr = np.degrees(np.linalg.norm(R.from_matrix(A[:3, :3].T @ B[:3, :3]).as_rotvec()))
        corr.append((tf[k, 0], dp, dr))
    corr = np.array(corr)
    lost = [t for t, s in st if s == 'LOST' and t < BAG_END]
    # ログ（警告は 2 秒に 1 回に間引かれている）
    log = open(D + name + '.log').read()
    rej = re.findall(r'\[(\d+\.\d+)\] \[guidedog_localization\]: 位置合わせを棄却：一致率 ([\d.]+)，補正 ([\d.]+) m / ([\d.]+) deg', log)
    init = re.findall(r'初期位置合わせ(成功|失敗)：(.*)', log)
    inb = inl[(inl[:, 0] > 0) & (inl[:, 0] < BAG_END)]
    print(f'== {name}: 初期化 {init[0][0] if init else "なし"} {init[0][1][:60] if init else ""}')
    print(f'   状態の変化: ' + ', '.join(f'{t:.1f}s {s}' for t, s in st))
    print(f'   LOST {len(lost)} 回（bag の終わり {BAG_END}s まで）  時刻 {[round(t,1) for t in lost]}')
    if len(inb): print(f'   走行中の一致率 平均 {inb[:,1].mean():.3f} 最小 {inb[:,1].min():.3f}（{inb[inb[:,1].argmin(),0]:.1f}s）  0.5 未満の回数 {(inb[:,1]<0.5).sum()}')
    cb = corr[(corr[:, 0] > 0) & (corr[:, 0] < BAG_END)]
    if len(cb): print(f'   map→odom の 0.5 s ごとの変化（ロボット位置で） 最大 {cb[:,1].max()*100:.1f} cm / {cb[:,2].max():.2f}°  合計 {cb[:,1].sum()/1:.2f} m')
    print(f'   棄却の警告（2 s に 1 回まで）{len(rej)} 件: ' + '; '.join(f'一致率 {a} 補正 {b} m/{c}°' for _, a, b, c in rej[:8]))
    for tl in lost:
        w = inb[(inb[:, 0] > tl - 4) & (inb[:, 0] < tl + 2)]
        c = cb[(cb[:, 0] > tl - 4) & (cb[:, 0] < tl + 2)]
        print(f'   LOST {tl:.1f}s の前後 4 s: 一致率 {np.round(w[:,1],2).tolist()}  補正最大 {c[:,1].max()*100 if len(c) else float("nan"):.1f} cm')
