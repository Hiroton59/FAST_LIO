"""地図を重力で水平にする．地図の横の .yaml の gravity_direction を −z に重ねる最小の回転で，原点のまわりに点を回す
（原点は動かさない．回転軸は水平なので yaw の向きは変わらない）．元の地図は上書きしない．
使い方: python3 level_map.py 入力.pcd 出力.pcd
出力の横に .yaml（gravity_direction [0, 0, -1]，掛けた回転，入力のメタデータ）を書く．
"""
import sys, os, datetime, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from clean_map import read_pcd, write_pcd


def read_gravity(yaml_path):
    for line in open(yaml_path):
        if line.startswith('gravity_direction:'):
            return np.array([float(v) for v in line.split('[')[1].split(']')[0].split(',')])
    raise RuntimeError(f'{yaml_path} に gravity_direction がありません')


def leveling_rotation(g):
    """g（下向き）を (0, 0, -1) に重ねる最小の回転（ロドリゲス）"""
    a = g / np.linalg.norm(g); b = np.array([0.0, 0.0, -1.0])
    v = np.cross(a, b); s = np.linalg.norm(v); c = a @ b
    if s < 1e-12:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * ((1 - c) / s ** 2)


if __name__ == '__main__':
    src, dst = sys.argv[1], sys.argv[2]
    assert os.path.abspath(src) != os.path.abspath(dst), '元の地図は上書きしない'
    sy, dy = os.path.splitext(src)[0] + '.yaml', os.path.splitext(dst)[0] + '.yaml'
    g = read_gravity(sy)
    Rl = leveling_rotation(g)
    x = read_pcd(src)
    write_pcd(dst, (Rl @ x.T).T)
    ang = np.degrees(np.arccos(np.clip(Rl.trace() / 2 - 0.5, -1, 1)))
    fwd = Rl @ np.array([1.0, 0, 0])
    print(f'重力 {np.round(g, 6)} を -z に：回転 {ang:.3f} deg，x 軸の向き（yaw）の変化 {np.degrees(np.arctan2(fwd[1], fwd[0])):.4f} deg -> {dst}')
    with open(dy, 'w') as f:
        f.write('# 地図のメタデータ（FAST_LIO/test/prior_map/level_map.py が重力で水平にした）\n')
        f.write('frame: map\n')
        f.write('gravity_direction: [0.000000000, 0.000000000, -1.000000000]\n')
        f.write(f'leveling: {{rotation_deg: {ang:.6f}, R: {np.round(Rl, 9).tolist()}, source: "{src}"}}\n')
        f.write(f'created: "{datetime.datetime.now().astimezone().isoformat(timespec="seconds")}"\n')
        f.write('# 以下は入力のメタデータ\n')
        for line in open(sy):
            f.write('# in: ' + line)
