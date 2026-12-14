"""既存の地図（FAST-LIO の map_save より前に作ったもの）のメタデータ map.yaml を作る．
使い方: python3 make_map_meta.py bag1 出力.yaml
地図の座標系 map は「bag 1 の起動時の base_link（取り付けの 15° だけ補正）」なので，
bag 1 の静止中の加速度の平均（IMU 座標系での上向き）を base_link→IMU の回転で map に直す．
"""
import sys, datetime, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from scipy.spatial.transform import Rotation as R

BASE_TO_IMU_XYZ = [0.2992, 0.0233, 0.0545]
BASE_TO_IMU_RPY = [0.0, 0.2618, 0.0]   # rad（静的 TF と同じ値）
bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
r.set_filter(rosbag2_py.StorageFilter(topics=['/livox/imu']))
d = []
while r.has_next():
    _, b, _ = r.read_next(); m = deserialize_message(b, Imu)
    a, w = m.linear_acceleration, m.angular_velocity
    d.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, a.x, a.y, a.z, w.x, w.y, w.z])
d = np.array(d); t = d[:, 0] - d[0, 0]
w = np.linalg.norm(d[:, 4:7] - d[:200, 4:7].mean(0), axis=1)
moving = np.where(w > 0.05)[0]; t_move = t[moving[0]] if len(moving) else t[-1]
st = d[t < min(t_move - 0.2, 5.0)]          # 静止区間（最大 5 s）
up_imu = st[:, 1:4].mean(0); up_imu /= np.linalg.norm(up_imu)
R_bi = R.from_euler('xyz', BASE_TO_IMU_RPY).as_matrix()
up_map = R_bi @ up_imu
g_map = -up_map
roll = np.degrees(np.arctan2(up_map[1], up_map[2])); pitch = np.degrees(np.arctan2(-up_map[0], np.hypot(up_map[1], up_map[2])))
with open(out, 'w') as f:
    f.write('# 地図のメタデータ（FAST_LIO/test/prior_map/make_map_meta.py が作った）\n')
    f.write('frame: map\n')
    f.write('# 重力の向き（map 座標系での単位ベクトル，下向き）．bag 1 の静止中の加速度の平均から\n')
    f.write(f'gravity_direction: [{g_map[0]:.9f}, {g_map[1]:.9f}, {g_map[2]:.9f}]\n')
    f.write(f'# map の上向きの傾き：roll {roll:.3f} deg，pitch {pitch:.3f} deg（静止 {len(st)} サンプル，{st[-1,0]-st[0,0]:.2f} s）\n')
    f.write(f'gravity_source: "static mean acceleration of {bag}"\n')
    f.write(f'source_bag: "{bag}"\n')
    f.write(f'extrinsic_base_to_imu: {{xyz: {BASE_TO_IMU_XYZ}, rpy_rad: {BASE_TO_IMU_RPY}}}\n')
    f.write('extrinsic_lidar_to_imu_T: [-0.011, -0.02329, 0.04412]\n')
    f.write(f'created: "{datetime.datetime.now().astimezone().isoformat(timespec="seconds")}"\n')
print(f'up in map: roll {roll:.3f} pitch {pitch:.3f}, gravity_direction {np.round(g_map, 6)} -> {out}')
