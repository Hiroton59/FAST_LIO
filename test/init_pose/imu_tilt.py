import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/livox/imu']))
    out = []
    while r.has_next():
        _, d, _ = r.read_next(); m = deserialize_message(d, Imu)
        a, w = m.linear_acceleration, m.angular_velocity
        out.append([m.header.stamp.sec + m.header.stamp.nanosec*1e-9, a.x, a.y, a.z, w.x, w.y, w.z])
    return np.array(out)
for bag in sys.argv[1:]:
    d = read(bag); t = d[:, 0] - d[0, 0]
    w = np.linalg.norm(d[:, 4:7] - d[:200, 4:7].mean(0), axis=1)
    moving = np.where(w > 0.05)[0]; t_move = t[moving[0]] if len(moving) else t[-1]
    st = d[t < min(t_move - 0.2, 5.0)]
    a = st[:, 1:4]; m = a.mean(0); g = m / np.linalg.norm(m)
    # IMU の傾き（重力 up 方向 = 加速度の平均方向）．roll, pitch（静的 TF と同じ ZYX の定義）
    roll = np.degrees(np.arctan2(g[1], g[2])); pitch = np.degrees(np.arctan2(-g[0], np.hypot(g[1], g[2])))
    sd = np.degrees(a.std(0) / np.linalg.norm(m) / np.sqrt(len(a)))
    print(f'{bag.split("/")[-1]}: static {t_move:.2f}s ({len(a)} samples), |a|={np.linalg.norm(m):.4f} (unit g?), mean acc {np.round(m,4)}')
    print(f'   roll {roll:+.3f} deg  pitch {pitch:+.3f} deg   (noise of the mean ~{sd.max():.4f} deg; raw acc std {np.round(a.std(0),4)})')
    np.save(bag.rstrip('/').split('/')[-1] + '_g.npy', g)
