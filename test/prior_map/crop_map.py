"""段階 5 の試験用の地図：地図の点を箱か平面で取り除き，横の .yaml（重力など）を写す．元の地図は上書きしない．
使い方: python3 crop_map.py 入力.pcd 出力.pcd box xmin xmax ymin ymax   （箱の中の点を除く．z は全部）
        python3 crop_map.py 入力.pcd 出力.pcd xgt x0                     （x > x0 の点を除く）
"""
import shutil
import sys
import numpy as np
import open3d as o3d

src, dst, kind = sys.argv[1], sys.argv[2], sys.argv[3]
assert src != dst
P = np.asarray(o3d.io.read_point_cloud(src).points)
if kind == 'box':
    x0, x1, y0, y1 = map(float, sys.argv[4:8])
    rm = (P[:, 0] > x0) & (P[:, 0] < x1) & (P[:, 1] > y0) & (P[:, 1] < y1)
elif kind == 'xgt':
    rm = P[:, 0] > float(sys.argv[4])
else:
    raise SystemExit('box か xgt')
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[~rm]))
o3d.io.write_point_cloud(dst, pc, write_ascii=False)
ys, yd = src.rsplit('.', 1)[0] + '.yaml', dst.rsplit('.', 1)[0] + '.yaml'
shutil.copy(ys, yd)
with open(yd, 'a') as f:
    f.write(f'# crop_map.py {" ".join(sys.argv[3:])}: removed {int(rm.sum())} of {len(P)} points from {src}\n')
print(f'{dst}: removed {int(rm.sum())} / {len(P)} points ({100 * rm.mean():.1f}%)')
