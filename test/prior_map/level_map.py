"""地図を重力で水平にする．地図の横の .yaml の gravity_direction を −z に重ねる最小の回転で，原点のまわりに点を回す
（原点は動かさない．回転軸は水平なので yaw の向きは変わらない）．元の地図は上書きしない．
使い方: python3 level_map.py 入力.pcd 出力.pcd [--gravity gx gy gz] [--ba bx by bz] [--source 説明]
  --gravity：入力の .yaml の gravity_direction の代わりに使う重力の向き（入力の地図の座標系）．
             地図作成の走行の終わりに FAST-LIO が推定した grav（バイアスと切り分けた値）を入れる（map_level2）．
  --ba：地図作成の走行の終わりの加速度のバイアス（IMU 座標系）．メタデータに書く（自己位置推定のバイアスと比べるため）．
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
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('src'); ap.add_argument('dst')
    ap.add_argument('--gravity', type=float, nargs=3); ap.add_argument('--ba', type=float, nargs=3)
    ap.add_argument('--source', default='')
    a = ap.parse_args()
    src, dst = a.src, a.dst
    assert os.path.abspath(src) != os.path.abspath(dst), '元の地図は上書きしない'
    sy, dy = os.path.splitext(src)[0] + '.yaml', os.path.splitext(dst)[0] + '.yaml'
    g = np.array(a.gravity) if a.gravity else read_gravity(sy)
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
        f.write(f'gravity_before_leveling: {np.round(g / np.linalg.norm(g), 9).tolist()}   # '
                + ('--gravity で与えた値．' + a.source if a.gravity else '入力の .yaml の gravity_direction') + '\n')
        if a.ba:
            f.write(f'accel_bias_mapping_end: {list(a.ba)}   # 地図作成の走行の終わりの加速度のバイアス [m/s²]（IMU 座標系）\n')
        f.write(f'created: "{datetime.datetime.now().astimezone().isoformat(timespec="seconds")}"\n')
        f.write('# 以下は入力のメタデータ\n')
        for line in open(sy):
            f.write('# in: ' + line)
