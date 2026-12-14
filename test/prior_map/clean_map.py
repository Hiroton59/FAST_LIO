"""地図から孤立した点（外れ値）を除いた地図を作る．元の地図は上書きしない．
使い方: python3 clean_map.py 入力.pcd 出力.pcd
基準：5 番目に近い点が √5 m より遠い点を除く（FAST-LIO の照合は近傍 5 点が √5 m 以内のときだけ面を当てはめるので，
そうした点は照合に使われず，地図に残しても意味がない）．入力の横に .yaml があれば出力の横に写す．
"""
import sys, os, shutil, numpy as np
from scipy.spatial import cKDTree

def read_pcd(p):
    b = open(p, 'rb').read(); i = b.index(b'DATA binary\n') + 12
    head = b[:i].decode()
    assert 'FIELDS x y z' in head and 'SIZE 4 4 4' in head, 'x y z の float だけの binary PCD を想定'
    return np.frombuffer(b[i:], dtype=np.float32).reshape(-1, 3)

def write_pcd(p, x):
    with open(p, 'wb') as f:
        f.write(('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(x)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(x)}\nDATA binary\n').encode())
        f.write(np.ascontiguousarray(x, dtype=np.float32).tobytes())

if __name__ == '__main__':
    src, dst = sys.argv[1], sys.argv[2]
    assert os.path.abspath(src) != os.path.abspath(dst), '元の地図は上書きしない'
    x = read_pcd(src)
    d, _ = cKDTree(x).query(x, k=6)          # 自分自身 + 5 点
    bad = d[:, 5] > np.sqrt(5.0)
    for p, dd in zip(x[bad], d[bad, 5]):
        print(f'除く: ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})  5 番目の近傍 {dd:.2f} m')
    write_pcd(dst, x[~bad])
    print(f'{len(x)} 点 -> {(~bad).sum()} 点（{bad.sum()} 点を除いた） -> {dst}')
    sy, dy = os.path.splitext(src)[0] + '.yaml', os.path.splitext(dst)[0] + '.yaml'
    if os.path.exists(sy):
        shutil.copy(sy, dy); print(f'メタデータを写した: {dy}')
