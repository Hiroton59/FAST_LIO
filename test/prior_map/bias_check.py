"""自己位置推定の加速度のバイアスを，地図作成の走行の終わりのバイアス（地図の .yaml の accel_bias_mapping_end）と比べる．
判定（事前に決めた基準）：自己位置推定の走行の終わりのバイアスとの差が各軸 0.03 m/s² 以内．
自己位置推定の走行の終わりの値は FAST-LIO の Log/mat_pre.txt（run_one.sh が 名前_mat_pre.txt に写す）の最後の行．
バイアスは数十秒かけて動く（bag 1 の地図作成で z は 10 s で −0.012，31〜46 s で −0.136 m/s²）ので，
地図作成の終わりと比べるのは走行の終わりの値にした（TI_level2 を走らせる前に決めた）．50 スキャン後の基準値も参考に出す．
使い方: python3 bias_check.py 地図.yaml 名前_mat_pre.txt 名前.fastlio.log
"""
import sys, re, numpy as np
ym, mat, log = sys.argv[1:4]
bm = None
for line in open(ym):
    if line.startswith('accel_bias_mapping_end:'):
        bm = np.array([float(v) for v in line.split('[')[1].split(']')[0].split(',')])
d = np.loadtxt(mat); t = d[:, 0]; ba = d[:, 19:22]; g = d[:, 22:25]
ref = None
for line in open(log):
    m = re.search(r'reference saved.*ba \[([-\d.]+) ([-\d.]+) ([-\d.]+)\]', line)
    if m:
        ref = np.array([float(x) for x in m.groups()])
gn = g / np.linalg.norm(g, axis=1)[:, None]
print(f'地図作成の終わりの ba {bm}')
print(f'自己位置推定の終わり（t={t[-1]:.1f} s）の ba {ba[-1].round(4)}，差 {(ba[-1] - bm).round(4)}')
if ref is not None:
    print(f'参考：50 スキャン後の基準値の ba {ref}，差 {(ref - bm).round(4)}')
for a, b in [(0, 15), (15, 30), (30, 60)]:
    m = (t >= a) & (t < b)
    if m.any():
        print(f'  {a}-{b} s の ba 平均 {ba[m].mean(0).round(4)}')
print(f'自己位置推定の終わりの重力と地図の重力（-z）の角度 {np.degrees(np.arccos(-gn[-1, 2])):.3f} deg')
ok = np.all(np.abs(ba[-1] - bm) <= 0.03)
print('判定：' + ('合格（各軸 0.03 m/s² 以内）' if ok else '不合格（0.03 m/s² を超える軸がある）'))
