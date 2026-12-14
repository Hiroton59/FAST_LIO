"""bag 2 の静止区間で /cloud_registered を 20 スキャン重ね，odom 座標系の PCD と T_odom_base を保存する．
ノードの初期位置合わせ（init_accumulate_scans: 20，静的 TF で odom に直す）と同じ入力を作る．
使い方: python3 dump_init_scans.py 出力の前置き --ros-args -p use_sim_time:=true
"""
import sys, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation as R

P = 0.2618
def H(rot, t):
    T = np.eye(4); T[:3, :3] = rot; T[:3, 3] = t; return T
# raw_bag_test.launch.py の静的 TF の既定値（正しい値）
T_odom_ci = H(R.from_euler('y', P).as_matrix(), [0.2992, 0.0233, 0.0545])
T_body_base = H(R.from_euler('y', -P).as_matrix(), [-0.2749, -0.0233, -0.1301])
T_START, N = 1.5, 20   # 最初の /Odometry から 1.5 s 後の 20 スキャン（静止区間は約 14 s）

class Dump(Node):
    def __init__(self, out):
        super().__init__('dump_init_scans')
        self.out = out; self.t0 = None; self.scans = []; self.T_ci_body = None; self.done = False
        self.create_subscription(Odometry, '/Odometry', self.odom, 100)
        self.create_subscription(PointCloud2, '/cloud_registered', self.cloud, 100)

    def odom(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None: self.t0 = t
        p, q = m.pose.pose.position, m.pose.pose.orientation
        if len(self.scans) < N:
            self.T_ci_body = H(R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), [p.x, p.y, p.z])

    def cloud(self, m):
        if self.done or self.t0 is None: return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - self.t0 < T_START: return
        pts = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True).astype(np.float64)
        self.scans.append(pts @ T_odom_ci[:3, :3].T + T_odom_ci[:3, 3])
        if len(self.scans) == N:
            self.save(t); self.done = True

    def save(self, t):
        pts = np.vstack(self.scans).astype(np.float32)
        with open(self.out + '_scan_odom.pcd', 'w') as f:
            f.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                    f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA ascii\n')
            np.savetxt(f, pts, fmt='%.5f')
        T = T_odom_ci @ self.T_ci_body @ T_body_base
        q = R.from_matrix(T[:3, :3]).as_quat()
        with open(self.out + '_T_odom_base.txt', 'w') as f:
            f.write(' '.join(f'{v:.6f}' for v in [*T[:3, 3], *q]) + '\n')
        self.get_logger().info(f'saved {len(pts)} points, scans {t - self.t0 - (N - 1) * 0.1:.2f}..{t - self.t0:.2f} s, '
                               f'T_odom_base {T[:3, 3]}, rpy {np.degrees(R.from_matrix(T[:3, :3]).as_euler("xyz"))}')

def main():
    rclpy.init(args=sys.argv)
    n = Dump(rclpy.utilities.remove_ros_args(sys.argv)[1])
    try:
        while rclpy.ok() and not n.done: rclpy.spin_once(n, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
