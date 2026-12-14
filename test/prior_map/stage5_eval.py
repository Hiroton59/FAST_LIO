"""段階 5 の解析．使い方:
  stage5_eval.py sep 分離型.json 統合型_rec4.npz ...     試験 1：分離型の localization/odom と統合型の localization/odom
  stage5_eval.py runs a_rec4.npz b_rec4.npz ...          回どうしの差（同じ stamp の位置の RMS・最大）
  stage5_eval.py csvruns a_odom.csv b_odom.csv ...       同（FAST-LIO 単体の /Odometry の csv）
  stage5_eval.py init 統合型.log ...                      試験 2：guidedog が FAST-LIO に送った初期位置の yaw と正しい yaw（−2.988 rad）の差
  stage5_eval.py static 走行_rec4.npz ...                 試験 7：静止区間（4〜12 s，45〜49 s）の yaw の揺れ
  stage5_eval.py time 名前_scans.txt ...                  試験 8：1 スキャンの処理時間
  stage5_eval.py status 走行_rec4.npz [外乱の秒]          status の遷移と，外乱からの秒数
  stage5_eval.py region 走行_rec4.npz x0                  試験 6：ロボットが x > x0 に入った時刻と最初の DEGRADED・LOST
  stage5_eval.py conv 基準_odom.csv ずらした_odom.csv ...  試験 3：基準の走行と同じ stamp で比べ，0.1 m・2° 以内に入って保った時刻と最後の 10 s の差
  stage5_eval.py runs2 外乱なし_rec4.npz a.npz b.npz ...   段階 5 のやり直し 4a の決定性：1 回目と各回の差（全区間）と，戻った後の区間
                                                         （2 回のうち遅い方が 0.1 m・2° 以内に戻って保った時刻の 5 s 後以降）の差
  stage5_eval.py odombase 走行_rec4.npz                  slam.launch.py の確認：/odom_base の受け取りの途切れ（初めて出てから記録の終わりまで）
  stage5_eval.py box 走行_rec4.npz xmin ymin              段階 5 のやり直し 6：ロボットが x > xmin かつ y > ymin にいた時刻と最初の DEGRADED・LOST
"""
import json
import re
import sys
import numpy as np
from scipy.spatial.transform import Rotation as R

B = 1796210110.73
NAMES = {-1: 'WAITING', 0: 'OK', 1: 'DEGRADED', 2: 'LOST'}


def yaw(q):
    return R.from_quat(q).as_euler('ZYX')[:, 0]


def pair(a, b):
    ia = {round(t, 3): i for i, t in enumerate(a[:, 0])}
    ii = [(ia[round(t, 3)], j) for j, t in enumerate(b[:, 0]) if round(t, 3) in ia]
    i, j = np.array(ii).T
    return a[i], b[j]


cmd, args = sys.argv[1], sys.argv[2:]
if cmd == 'sep':
    ref = np.array(json.load(open(args[0]))['loc'])
    for f in args[1:]:
        l = np.load(f)['loc']
        t = ref[:, 0]; m = (t >= l[0, 0]) & (t <= l[-1, 0]); t = t[m]
        p = np.stack([np.interp(t, l[:, 0], l[:, i]) for i in (1, 2)], 1)
        d = np.linalg.norm(p - ref[m, 1:3], axis=1)
        y = np.interp(t, l[:, 0], np.unwrap(yaw(l[:, 4:8])))
        dy = np.degrees(np.angle(np.exp(1j * (y - yaw(ref[m, 4:8])))))
        print(f'{f}: n={len(t)} xy RMS {np.sqrt((d ** 2).mean()):.4f} m，最大 {d.max():.4f} m（{t[d.argmax()] - B:.1f} s），yaw 最大 {abs(dy).max():.2f} deg')
elif cmd in ('runs', 'csvruns'):
    ld = (lambda f: np.load(f)['loc']) if cmd == 'runs' else (lambda f: np.loadtxt(f, delimiter=','))
    L = [ld(f) for f in args]
    for k in range(1, len(L)):
        a, b = pair(L[0], L[k])
        d = np.linalg.norm(a[:, 1:4] - b[:, 1:4], axis=1)
        dr = np.degrees((R.from_quat(a[:, 4:8]) * R.from_quat(b[:, 4:8]).inv()).magnitude())
        print(f'{args[0]} vs {args[k]}: 共通 {len(d)} 個，位置 RMS {np.sqrt((d ** 2).mean()) * 1000:.3f} mm，最大 {d.max() * 1000:.3f} mm，回転 最大 {dr.max():.4f} deg')
elif cmd == 'init':
    for f in args:
        s = open(f).read()
        m = re.search(r'FAST-LIO に初期位置を送りました：\(([-\d.]+), ([-\d.]+), ([-\d.]+)\)，roll ([-\d.]+) pitch ([-\d.]+) yaw ([-\d.]+) deg', s)
        if not m:
            print(f'{f}: 初期位置を送っていない'); continue
        yw = float(m.group(6)); e = (yw - np.degrees(-2.988) + 180) % 360 - 180
        print(f'{f}: 送った (x, y) = ({m.group(1)}, {m.group(2)})，yaw {yw:.3f} deg，正しい yaw {np.degrees(-2.988):.3f} deg との差 {e:+.3f} deg，'
              f'LOST {len(re.findall("LOST：", s))} 回')
elif cmd == 'static':
    for f in args:
        l = np.load(f)['loc']; t = l[:, 0] - B; yw = np.degrees(np.unwrap(yaw(l[:, 4:8])))
        out = []
        for a, b in ((4.0, 12.0), (45.0, 49.0)):
            m = (t >= a) & (t <= b)
            if m.sum() > 2:
                out.append(f'{a:.0f}〜{b:.0f} s：yaw 標準偏差 {yw[m].std():.4f} deg，最大−最小 {np.ptp(yw[m]):.4f} deg，位置の最大−最小 {np.ptp(l[m, 1]):.4f} / {np.ptp(l[m, 2]):.4f} m（{m.sum()} 個）')
        print(f + '：' + '；'.join(out))
elif cmd == 'time':
    for f in args:
        d = np.loadtxt(f)
        k = d[:, 1].argmax()
        print(f'{f}: {len(d)} スキャン，平均 {d[:, 1].mean():.2f} ms，中央値 {np.median(d[:, 1]):.2f}，最大 {d[k, 1]:.2f} ms'
              f'（t={d[k, 0]:.2f} s，歪み補正後 {int(d[k, 2])} 点，間引き後 {int(d[k, 3])} 点，effct {int(d[k, 4])}），上位 3 {np.sort(d[:, 1])[-3:][::-1].round(2).tolist()}')
elif cmd == 'conv':
    ref = np.loadtxt(args[0], delimiter=',')
    for f in args[1:]:
        a, b = pair(ref, np.loadtxt(f, delimiter=','))
        d = np.linalg.norm(a[:, 1:4] - b[:, 1:4], axis=1)
        dr = np.degrees((R.from_quat(a[:, 4:8]) * R.from_quat(b[:, 4:8]).inv()).magnitude())
        bad = (d > 0.1) | (dr > 2.0); t = a[:, 0] - B
        k = np.where(bad)[0]
        tin = (t[k[-1] + 1] if len(k) and k[-1] + 1 < len(t) else None) if len(k) else t[0]
        last = t >= t[-1] - 10
        print(f'{f}: 最初の差 {d[0]:.3f} m / {dr[0]:.2f} deg，' + (f'0.1 m・2° 以内に入って保った時刻 {tin:.2f} s' if tin is not None else '**0.1 m・2° 以内に戻らなかった**')
              + f'，最後の 10 s の差 最大 {d[last].max():.4f} m / {dr[last].max():.3f} deg，全体の最大 {d.max():.3f} m')
elif cmd == 'status':
    d = np.load(args[0]); st = d['status']; inj = float(args[1]) if len(args) > 1 else None
    prev = None
    for t, s in st:
        if s != prev:
            print(f'  {NAMES.get(int(s), s)} at {t - B:.2f} s' + (f'（外乱から {t - B - inj:+.2f} s）' if inj is not None else ''))
            prev = s
elif cmd == 'region':
    d = np.load(args[0]); l = d['loc']; x0 = float(args[1]); st = d['status']
    i = np.where(l[:, 1] > x0)[0]
    tin = l[i[0], 0] - B if len(i) else None
    print(f'  ロボットが x > {x0} に入った時刻：' + (f'{tin:.2f} s' if tin is not None else '入らなかった'))
    for code in (1, 2):
        k = np.where((st[:, 1] == code) & (st[:, 0] - B > 4.0))[0]
        if len(k):
            t = st[k[0], 0] - B
            print(f'  最初の {NAMES[code]}（4 s 以降）：{t:.2f} s' + (f'（入ってから {t - tin:+.2f} s）' if tin is not None else ''))
        else:
            print(f'  {NAMES[code]}：なし')
elif cmd == 'runs2':
    nom = np.load(args[0])['loc']

    def rec_time(l):
        a, b = pair(nom, l)
        d = np.linalg.norm(a[:, 1:3] - b[:, 1:3], axis=1)
        dr = np.degrees((R.from_quat(a[:, 4:8]) * R.from_quat(b[:, 4:8]).inv()).magnitude())
        k = np.where((d > 0.1) | (dr > 2.0))[0]
        if not len(k):
            return a[0, 0]
        return a[k[-1] + 1, 0] if k[-1] + 1 < len(a) else None
    L = [np.load(f)['loc'] for f in args[1:]]
    T = [rec_time(l) for l in L]
    for k in range(1, len(L)):
        a, b = pair(L[0], L[k])
        d = np.linalg.norm(a[:, 1:4] - b[:, 1:4], axis=1)
        out = f'{args[1]} vs {args[k + 1]}: 全区間 位置 RMS {np.sqrt((d ** 2).mean()) * 1000:.3f} mm，最大 {d.max() * 1000:.3f} mm'
        if T[0] is None or T[k] is None:
            out += '；戻らなかった回があるので戻った後の区間は出さない'
        else:
            t0 = max(T[0], T[k]) + 5.0; m = a[:, 0] >= t0
            out += (f'；戻った後（{t0 - B:.2f} s 以降，{m.sum()} 個）位置 RMS {np.sqrt((d[m] ** 2).mean()) * 1000:.3f} mm，最大 {d[m].max() * 1000:.3f} mm'
                    if m.any() else '；戻った後の区間が無い')
        print(out)
elif cmd == 'box':
    d = np.load(args[0]); l = d['loc']; x0, y0 = float(args[1]), float(args[2]); st = d['status']
    i = np.where((l[:, 1] > x0) & (l[:, 2] > y0))[0]
    if len(i):
        print(f'  ロボットが x > {x0} かつ y > {y0} にいた時刻（localization/odom）：{l[i[0], 0] - B:.2f}〜{l[i[-1], 0] - B:.2f} s')
    else:
        print(f'  ロボットは x > {x0} かつ y > {y0} に入らなかった（localization/odom）')
    for code in (1, 2):
        k = np.where((st[:, 1] == code) & (st[:, 0] - B > 4.0))[0]
        print(f'  最初の {NAMES[code]}（4 s 以降）：' + (f'{st[k[0], 0] - B:.2f} s' if len(k) else 'なし'))
elif cmd == 'odombase':
    for f in args:
        ob = np.load(f)['odom_base']
        if not len(ob):
            print(f'{f}: /odom_base を受け取っていない'); continue
        t = ob[:, -1]; g = np.diff(t); k = g.argmax()
        print(f'{f}: /odom_base {len(t)} 個，{t[0] - B:.2f}〜{t[-1] - B:.2f} s，受け取りの途切れ 最大 {g[k]:.3f} s（{t[k] - B:.2f} s）')
