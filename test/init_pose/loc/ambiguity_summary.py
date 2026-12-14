"""init_ambiguity の CSV から，初期位置ごとに 1 位と 2 位の一致率の差と比を出す．
使い方: python3 ambiguity_summary.py ambiguity.csv

- 使うのは「粗い NDT（2 m）→ 仕上げの NDT（1 m）」の行（ndt2+1）．
- 収束先が 0.3 m・5° 以内のものは同じ解とみなし，2 位は 1 位と別の解のうち最大のものとする．
- 正しい姿勢は，正しい初期位置からの以前の検証（一致率 0.94）の解 (−1.46, −0.04, −171.3°) とする．
- 「正しい解が候補に入らなかった場合」として，正しい解を除いた候補での 1 位と 2 位も出す
  （ノードの今の探索（±30°）で (0, 0, 0) から始めたときがこれに当たる）．
"""
import sys, numpy as np
REF = (-1.46, -0.04, -171.3)

def same(a, b):
    dyaw = (a[2] - b[2] + 180) % 360 - 180
    return np.hypot(a[0] - b[0], a[1] - b[1]) < 0.3 and abs(dyaw) < 5

rows = [l.strip().split(',') for l in open(sys.argv[1]) if l[0] in '-0123456789']
for start in sorted({(r[0], r[1]) for r in rows}, key=lambda s: s != ('-1.45', '-0.05')):
    for method in ('ndt2+1', 'initialAlign'):
        c = [(float(r[4]), (float(r[6]), float(r[7]), float(r[8])), r[2]) for r in rows
             if (r[0], r[1]) == start and r[3] == method]
        c.sort(key=lambda x: -x[0])
        def top2(cands):
            first = cands[0]
            second = next((x for x in cands[1:] if not same(x[1], first[1])), None)
            return first, second
        f, s = top2(c)
        ok = same(f[1], REF)
        print(f'({start[0]}, {start[1]}) {method:12s} 1 位 {f[0]:.3f}（yaw {f[1][2]:7.1f}°，{"正しい" if ok else "誤り"}，開始 {f[2]}°）'
              f' 2 位 {s[0]:.3f}（yaw {s[1][2]:7.1f}°） 差 {f[0] - s[0]:.3f} 比 {f[0] / s[0]:.3f}')
        wrong = [x for x in c if not same(x[1], REF)]
        if len(wrong) >= 2:
            f, s = top2(wrong)
            print(f'{"":17s}正しい解を除くと: 1 位 {f[0]:.3f}（yaw {f[1][2]:7.1f}°） 2 位 {s[0]:.3f}（yaw {s[1][2]:7.1f}°）'
                  f' 差 {f[0] - s[0]:.3f} 比 {f[0] / s[0]:.3f}')
