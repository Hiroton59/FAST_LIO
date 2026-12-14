"""段階 4：localization.stop_tf_when_lost の走行の確認．
使い方: python3 tf_stop_check.py 走行_rec4.npz 走行.tracker.log 走行.tracker_start.log
TF map→body の途切れ，/odom_base の途切れ，追従ノードが止まった時刻（ログの壁時計を ~/start の時刻で sim time に直す），
TF が戻った直後の /odom_base の速度を出す．
"""
import re
import sys
import numpy as np

B = 1796210110.73
d = np.load(sys.argv[1])
tf, ob, st = d['tf'], d['odom_base'], d['status']
g = np.diff(tf[:, 0]); k = np.argmax(g)
print(f'TF map→body：stamp の最大の途切れ {g[k]:.3f} s（{tf[k, 0] - B:.3f} → {tf[k + 1, 0] - B:.3f} s）')
g2 = np.diff(ob[:, -1]); k2 = np.argmax(g2)
print(f'/odom_base：受け取りの最大の途切れ {g2[k2]:.3f} s（最後 {ob[k2, -1] - B:.3f} s，再開 {ob[k2 + 1, -1] - B:.3f} s）')
prev = None
for t, s in st:
    if s != prev:
        print(f'  status {["OK", "DEGRADED", "LOST"][int(s)] if s >= 0 else "WAITING"} at {t - B:.2f} s')
        prev = s
log = open(sys.argv[2]).read()
m0 = re.search(r'\[(\d+\.\d+)\] \[go2_trajectory_tracker\]: trajectory tracking started', log)
m1 = re.search(r'\[(\d+\.\d+)\] \[go2_trajectory_tracker\]: pose lost: (.*)', log)
ms = re.search(r'start at ([\d.]+) s: True', open(sys.argv[3]).read())
if m0 and m1 and ms:
    t_lost = float(ms.group(1)) + float(m1.group(1)) - float(m0.group(1))
    print(f'追従：~/start {float(ms.group(1)):.2f} s，「pose lost」 約 {t_lost:.2f} s（TF の最後の stamp から {t_lost - (tf[k, 0] - B):.2f} s）：{m1.group(2)}')
    print('  止まり方（ログ）：' + '；'.join(re.findall(r'\]: (stop: .*)', log)))
else:
    print('追従：「pose lost」が見つからない')
v = np.linalg.norm(ob[:, 8:11], axis=1)
print(f'TF が戻った直後の /odom_base：|v| {v[k2 + 1]:.2f} m/s，|wz| {abs(ob[k2 + 1, 13]):.2f} rad/s（途切れをまたぐ差分）')
inj = float(d['injected'][0]) - B
w = (ob[:, 0] - B >= inj - 0.05) & (ob[:, 0] - B <= inj + 0.3)
print(f'外乱（{inj:.2f} s）の直後の /odom_base：|v| 最大 {v[w].max():.2f} m/s（base_odom_node は姿勢の差分で速度を出す）')
